"""No-flight readiness probe using the real PX4 and VIO feedback streams."""
import argparse
import json
import os
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from px4_msgs.msg import EstimatorStatusFlags, VehicleAttitude, VehicleLandDetected, VehicleLocalPosition, VehicleStatus

from direct_mission import Frame, Mission
from land_feedback import LandFeedback, LandLease
from offboard_lease import NAV_OFFBOARD


def versioned(name, cls):
    version = getattr(cls, "MESSAGE_VERSION", 0)
    return f"/fmu/out/{name}" + (f"_v{version}" if version else "")


class Preflight(Node):
    def __init__(self):
        super().__init__("rm27_direct_preflight")
        self.samples, self.counts = {}, {}
        self.health = None
        self.clock = None
        self.clock_epoch = 0
        self.land = LandLease()
        self.any_armed = False
        self.mission = Mission()  # No synthetic survey, clearance, height or stopped-motor evidence.
        for name, kind in (("status", VehicleStatus), ("local_position", VehicleLocalPosition),
                           ("land_detected", VehicleLandDetected), ("attitude", VehicleAttitude),
                           ("estimator_status_flags", EstimatorStatusFlags)):
            px_name = name if name == "estimator_status_flags" else f"vehicle_{name}"
            self.create_subscription(kind, versioned(px_name, kind),
                                     lambda msg, name=name: self.recv(name, msg), qos_profile_sensor_data)
        self.create_subscription(String, "/vio/navigation_health", self.recv_health, qos_profile_sensor_data)
        self.create_subscription(Clock, "/clock", self.recv_clock, qos_profile_sensor_data)

    def recv_clock(self, msg):
        sim = msg.clock.sec + msg.clock.nanosec/1e9
        if self.clock is not None and sim < self.clock[0]:
            self.clock_epoch += 1
        self.clock = (sim, time.monotonic(), self.clock_epoch)

    def recv_health(self, msg):
        try:
            obj = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if isinstance(obj, dict):
            self.health = (obj, time.monotonic())
            self.counts["vio_health"] = self.counts.get("vio_health", 0) + 1

    def recv(self, name, msg):
        now = time.monotonic()
        if name == "status" and msg.arming_state == VehicleStatus.ARMING_STATE_ARMED:
            self.any_armed = True
        previous = self.samples.get(name)
        if msg.timestamp <= 0 or previous is not None and msg.timestamp <= previous[0].timestamp:
            return
        self.samples[name] = (msg, now)
        self.counts[name] = self.counts.get(name, 0) + 1
        clock = self.clock
        if name == "land_detected" and clock and 0 <= now-clock[1] <= .20:
            self.land.ingest(LandFeedback(msg.landed, msg.ground_contact, msg.freefall, int(msg.timestamp),
                                          clock[0], now, clock[2]),
                             wall_minus_publish_s=(time.time_ns()//1000-int(msg.timestamp))/1e6)

    def recent(self, name, when, max_age):
        item = self.samples.get(name)
        return item[0] if item and 0 <= when-item[1] <= max_age else None

    def step(self, now, start, stop=False):
        status = self.recent("status", now, 1.30)
        local = self.recent("local_position", now, .30)
        flags = self.recent("estimator_status_flags", now, 1.6)
        attitude = self.recent("attitude", now, .20)
        c = self.clock
        land = self.land.current(now_sim_s=c[0], now_wall_s=now, clock_received_wall_s=c[1],
                                 sim_epoch=c[2]) if c else None
        vio = self.health[0] if self.health and 0 <= now-self.health[1] <= .8 else None
        f = Frame(now=now, start=start, human_stop=stop, fresh=bool(status and land and attitude),
                  armed=(status.arming_state == VehicleStatus.ARMING_STATE_ARMED) if status else None,
                  offboard=(status.nav_state == NAV_OFFBOARD) if status else None,
                  landed=land.landed if land else None, contact=land.contact if land else None)
        intent = self.mission.step(f)
        if intent.kind not in ("NONE", "RELINQUISH"):
            raise RuntimeError(f"unexpected executable intent in an observation-only run: {intent.kind}")
        blockers = {
            "current_px4_feedback": not f.fresh,
            "on_ground": not bool(land and land.landed and land.contact and not land.freefall),
            "px4_preflight_clear": not bool(status and status.pre_flight_checks_pass and not status.failsafe),
            "valid_local_position": not bool(local and local.xy_valid and local.z_valid and local.v_xy_valid
                                             and local.v_z_valid and local.heading_good_for_control),
            "visual_fusion_flags": not bool(flags and flags.cs_ev_pos and flags.cs_ev_vel and flags.cs_ev_hgt),
            "vio_bridge_ready": not bool(vio and vio.get("navigation_ready") is True),
            "verified_hpad_reference": True,
            "verified_motor_stop": True,
            "independent_height_and_clearance": True,
        }
        return intent, [k for k,v in blockers.items() if v], (vio.get("reason") if vio is not None else None)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("report", type=Path)
    p.add_argument("--stop", action="store_true", help="inject a test stop event into the task only")
    args = p.parse_args()
    if not (os.environ.get("ROS_DOMAIN_ID") == "63"
            and os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") == "LOCALHOST"
            and os.environ.get("GZ_PARTITION", "").startswith("rm27_mission_preflight_")):
        p.error("private SITL wrapper is required")
    rclpy.init()
    node = Preflight()
    events = []
    ready = None
    deadline = time.monotonic()+52
    history = None
    first_vio = None
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.04)
            now = time.monotonic()
            if ready is None and node.step(now, None)[1].count("current_px4_feedback") == 0:
                ready = now
                deadline = now + 45.
            elapsed = now-ready if ready is not None else 0.
            # One simulated button edge, not a simulated RC switch or flight input stream.
            event = elapsed >= .65 if ready is not None else None
            stop = args.stop and first_vio is not None and ready is not None and now-max(first_vio,ready) >= 12.
            intent, blockers, why = node.step(now, event, stop=stop)
            snapshot = (intent.phase, tuple(blockers), why)
            if snapshot != history:
                events.append(dict(at_s=round(elapsed, 3), phase=intent.phase, blockers=blockers,
                                   vio_reason=why, intent=intent.kind))
                history = snapshot
            if first_vio is None and node.counts.get("vio_health", 0):
                first_vio = now
            if ready is not None and first_vio is not None and now-max(first_vio,ready) >= (14.5 if args.stop else 12.):
                break
            if node.any_armed:
                break
        expected = "HUMAN_STOP" if args.stop else "PREFLIGHT"
        verdict = ("PASS" if ready is not None and first_vio is not None and node.mission.phase == expected and not node.any_armed
                   and any(x["phase"] == "PREFLIGHT" for x in events) else "FAIL")
        args.report.write_text(json.dumps(dict(scope="live PX4/VIO observation; no control publishers",
            verdict=verdict, any_armed=node.any_armed, message_counts=node.counts, events=events), indent=2)+"\n")
        return int(verdict != "PASS")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
