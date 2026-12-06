"""One writer for the private f04 SITL. The disarmed gate cannot send ARM."""
import argparse
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import secrets
import statistics
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import (FailsafeFlags, OffboardControlMode,
                          VehicleAttitudeSetpoint, VehicleCommand, VehicleCommandAck,
                          VehicleControlMode, VehicleStatus)

from attitude_bootstrap_observe import Observe, continuity, span
from direct_mission import StartEdge
from direct_offboard_probe import wire, stamp
from offboard_lease import AuthorityFeedback, NAV_OFFBOARD, OffboardLease
from pressure_height import pressure_height_m


SOURCE_SYSTEM = 245
MODE = VehicleCommand.VEHICLE_CMD_DO_SET_MODE
ARM_DISARM = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
ARMED = VehicleStatus.ARMING_STATE_ARMED
DISARMED = VehicleStatus.ARMING_STATE_DISARMED


@dataclass
class Command:
    command: int
    component: int
    timestamp: int
    mono_s: float
    status_us: int
    action: str
    result: int | None = None


class Control(Observe):
    def __init__(self, directory):
        super().__init__(directory)
        self.events = (directory/"timeline.jsonl").open("w", buffering=1)
        self.pressure_log = (directory/"raw_pressure.csv").open("w", buffering=1)
        self.pressure_log.write("exposure_us,clock_us,host_wall_us,mono_s,pressure_pa\n")
        self.phase = "WAIT_START"
        self.start_edge = StartEdge()
        self.start_count = 0
        self.human_stop = False
        self.command = None
        self.components = iter(secrets.SystemRandom().sample(range(150, 240), 32))
        self.status_health = None
        self.lease = None
        self.setter = {}
        self.sub_topics = {}
        for kind, name in ((VehicleControlMode,"control_mode"), (FailsafeFlags,"failsafe_flags")):
            path = "vehicle_" + name if name == "control_mode" else name
            topic = wire("/fmu/out/"+path, kind)
            self.create_subscription(kind, topic, lambda msg, n=name: self.recv(n,msg), qos_profile_sensor_data)
            self.sub_topics[name] = topic
        self.create_subscription(VehicleCommandAck, wire("/fmu/out/vehicle_command_ack",VehicleCommandAck),
                                 self.ack, qos_profile_sensor_data)
        for kind, name in ((OffboardControlMode,"offboard_control_mode"),
                           (VehicleAttitudeSetpoint,"vehicle_attitude_setpoint"),
                           (VehicleCommand,"vehicle_command")):
            topic = wire("/fmu/in/"+name,kind)
            self.setter[name] = self.create_publisher(kind, topic, 5)

    def emit(self, event, **values):
        self.events.write(json.dumps(dict(event=event,phase=self.phase,mono_s=time.monotonic(),
                                         wall_us=stamp(),sim_s=self.clock[0] if self.clock else None,
                                         **values), allow_nan=False)+"\n")

    def move(self, phase, **values):
        self.phase = phase
        self.emit("stage", **values)

    def recv_pressure(self, msg):
        n = len(self.pressures)
        newest = self.pressures[-1][0] if n else 0
        super().recv_pressure(msg)
        if self.pressures and self.pressures[-1][0] > newest:
            t,p = self.pressures[-1]
            sim = round(self.clock[0]*1e6) if self.clock else ""
            self.pressure_log.write(f"{t},{sim},{stamp()},{time.monotonic():.6f},{p:.8f}\n")

    def recv(self, name, msg):
        # PX4's XRCE agent emits system-epoch timestamps, not Gazebo exposure time.
        if not -100_000 <= stamp()-int(msg.timestamp) <= 420_000:
            return
        old = self.samples.get(name)
        super().recv(name,msg)
        if old is self.samples.get(name):
            return
        if name == "status":
            self.emit("status", source_us=msg.timestamp, nav=msg.nav_state, armed=msg.arming_state,
                      gcs_lost=msg.gcs_connection_lost, preflight=msg.pre_flight_checks_pass,
                      failsafe=msg.failsafe)
        elif name == "land_detected":
            self.emit("land", source_us=msg.timestamp, landed=msg.landed,
                      contact=msg.ground_contact, maybe=msg.maybe_landed, freefall=msg.freefall)
        elif name == "control_mode":
            self.emit("control", source_us=msg.timestamp, nav=msg.source_id, offboard=msg.flag_control_offboard_enabled,
                      attitude=msg.flag_control_attitude_enabled, position=msg.flag_control_position_enabled)

    def ack(self, msg):
        p = self.command
        now = time.monotonic()
        if (p and p.result is None and msg.command == p.command
                and (msg.target_system, msg.target_component) == (SOURCE_SYSTEM,p.component)
                and 0. <= now-p.mono_s <= 3.
                and p.timestamp-300_000 <= msg.timestamp <= stamp()+100_000):
            p.result = int(msg.result)
            self.emit("ack", source_us=msg.timestamp, action=p.action, command=p.command,
                      component=p.component, result=p.result)
            if p.action == "OFFBOARD" and self.lease is not None:
                self.lease.on_mode_ack(accepting=p.result==0, received_s=now)

    def unique_writer(self):
        return all(self.count_publishers(p.topic_name) == 1 and p.get_subscription_count() >= 1
                   for p in self.setter.values())

    def command_params(self, action):
        return None

    def send(self, action, status):
        # The disarmed adapter cannot construct an ARM message.
        params = {"OFFBOARD": (MODE,1.,6.), "RELEASE": (MODE,1.,2.)}
        code, p1, p2 = params.get(action) or self.command_params(action)
        m = VehicleCommand()
        m.timestamp,m.command=stamp(),code
        m.param1,m.param2 = p1,p2
        m.source_system,m.source_component=SOURCE_SYSTEM,next(self.components)
        m.target_system,m.target_component=1,1
        m.from_external=True
        self.command = Command(code,m.source_component,m.timestamp,time.monotonic(),int(status.timestamp),action)
        self.setter["vehicle_command"].publish(m)
        self.emit("request", action=action, command=code, component=m.source_component,
                  command_wall_us=m.timestamp, old_status_us=int(status.timestamp), param1=p1, param2=p2)

    def neutral(self, q):
        ts = stamp()
        a = VehicleAttitudeSetpoint(timestamp=ts, q_d=list(q), thrust_body=[0.,0.,0.])
        m = OffboardControlMode(timestamp=ts, attitude=True)
        self.setter["vehicle_attitude_setpoint"].publish(a)
        self.setter["offboard_control_mode"].publish(m)

    def f04_loaded(self):
        path = self.directory/"f04_opened.txt"
        textures = self.directory.parent/"arena_texture_tuned_f04"/"rmuc_2027"
        expected = {"model.sdf",*(f"meshes/{x.name}" for x in (textures/"meshes").glob("*.png"))}
        return len(expected) == 32 and path.is_file() and set(path.read_text().splitlines()) == expected

    def current_land(self, now, *, route_in_flight=False):
        c = self.clock
        return self.land.current(now_sim_s=c[0],now_wall_s=now,clock_received_wall_s=c[1],
                                 sim_epoch=c[2],route_in_flight=route_in_flight) if c else None

    def attitude_control(self, now):
        m = self.recent("control_mode", now, 1.0)
        return (m and m.flag_control_offboard_enabled
                and m.flag_control_attitude_enabled and not m.flag_multicopter_position_control_enabled
                and not any((m.flag_control_position_enabled,m.flag_control_velocity_enabled,
                             m.flag_control_acceleration_enabled,m.flag_control_altitude_enabled,
                             m.flag_control_climb_rate_enabled,m.flag_control_termination_enabled)))

    def init_ready(self, now):
        c = self.clock
        rows = continuity(self.pairs[-90:])
        if not (c and rows and len(rows)>=25 and span(rows)>=3.
                and c[2] == 0 and -.02 <= c[0]-rows[-1]["sim_us"]/1e6 <= .4
                and max(math.dist(r["tag"][:2],r["stereo"][:2]) for r in rows) <= .10
                and self.f04_loaded()):
            return False
        p0 = statistics.median(r["pressure_pa"] for r in rows)
        raw = [pressure_height_m(r["pressure_pa"],p0) for r in rows]
        smooth = [statistics.mean(raw[i:i+5]) for i in range(len(raw)-4)]
        if max(smooth)-min(smooth) > .60:
            return False
        self.emit("reference_locked", pressure_zero_pa=p0, sync_count=len(rows), sync_span_s=span(rows),
                  attitude_epoch=rows[-1]["attitude_epoch"], horizontal_agreement_max_m=
                  max(math.dist(r["tag"][:2],r["stereo"][:2]) for r in rows))
        (self.directory/"hpad_pairs.json").write_text(json.dumps(rows,indent=2)+"\n")
        return True

    def finish(self, why):
        good = self.phase == "COMPLETE" and not self.any_armed
        self.emit("finish",reason=why,verdict="PASS" if good else "FAIL")
        (self.directory/"control_result.json").write_text(json.dumps(dict(
            scope="disarmed attitude-Offboard test; no ARM path", verdict="PASS" if good else "FAIL",
            phase=self.phase, first_failure=None if good else why, start_count=self.start_count,
            any_armed=self.any_armed, counts=self.counts),indent=2)+"\n")
        return int(not good)

    def loop(self, executor=None):
        t0 = time.monotonic()
        started = False
        last_tick = 0.
        status_confirm = set()
        while time.monotonic()-t0 < 53.:
            (rclpy.spin_once(self, timeout_sec=.01) if executor is None else executor.spin_once(timeout_sec=.01))
            now = time.monotonic()
            if now-last_tick < .035:
                continue
            last_tick = now
            if self.any_armed:
                return self.finish("unexpected_arm")
            self.pair()
            status = self.recent("status",now,1.05)
            att = self.recent("attitude",now,.18)
            land = self.current_land(now)
            if self.phase == "WAIT_START":
                if status and att and land and self.start_edge.update(now,now-t0 >= .55):
                    self.start_count += 1
                    self.move("PREFLIGHT")
                elif not (status and att and land):
                    self.start_edge.update(now,False)
                continue
            ok = (status and (status.system_id,status.component_id)==(1,1) and not status.failsafe
                  and not status.gcs_connection_lost and status.arming_state==DISARMED and att and land
                  and land.landed and land.contact and not land.freefall and self.clock[2]==0
                  and self.unique_writer() and abs(float(att.q[0])) <= 1.
                  and .98 <= math.hypot(*att.q) <= 1.02)
            if self.phase == "PREFLIGHT":
                if not ok or status.nav_state == NAV_OFFBOARD or not self.init_ready(now):
                    continue
                self.lease = OffboardLease(after_sample_us=int(att.timestamp)-1,
                                           reference=(self.clock[2],int(att.quat_reset_counter)),
                                           status_age_limit=1.1)
                self.move("ACQUIRE", starting_nav=status.nav_state,
                          preflight_for_old_mode=status.pre_flight_checks_pass)
            if not ok:
                return self.finish("ground_feedback_or_writer_lost")
            if self.phase == "RELEASE":
                p = self.command
                m = self.recent("control_mode", now, 1.05)
                if p.result is not None and p.result != 0:
                    return self.finish("px4_denied_ground_release")
                if (p.result == 0 and status.timestamp > p.status_us and status.nav_state != NAV_OFFBOARD
                        and m and not m.flag_control_offboard_enabled and m.timestamp > p.status_us):
                    self.move("COMPLETE", nav=status.nav_state)
                    return self.finish("mode_acquired_then_released")
                if now-p.mono_s > 3:
                    return self.finish("ground_release_unconfirmed")
                continue
            f = AuthorityFeedback(now,now-self.samples["status"][1],status.nav_state,False,
                                  status.failsafe,(self.clock[2],int(att.quat_reset_counter)),
                                  bool(ok),int(att.timestamp))
            action = self.lease.update(f,neutral_published=started)
            if action == "RELEASE":
                return self.finish(self.lease.reason)
            self.neutral(att.q)
            started = True
            if action == "REQUEST_OFFBOARD":
                self.send("OFFBOARD",status)
            if action in ("ALLOW_ARM_CHECKS","OFFBOARD_OWNED") and self.phase == "ACQUIRE":
                p = self.command
                if (p.result == 0 and status.timestamp > p.status_us and self.attitude_control(now)
                        and status.pre_flight_checks_pass):
                    status_confirm.add(status.timestamp)
                    if len(status_confirm) >= 3:
                        self.move("PREFLIGHT_PASSED_IN_ATTITUDE_OFFBOARD", confirmations=len(status_confirm))
                        self.send("RELEASE",status)
                        self.move("RELEASE")
                elif action == "OFFBOARD_OWNED" and now-p.mono_s > 5:
                    return self.finish("actual_attitude_offboard_or_preflight_not_confirmed")
        return self.finish("timed_out_waiting_for_"+self.phase.lower())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory",type=Path)
    args = parser.parse_args()
    if (os.environ.get("ROS_DOMAIN_ID") != "63" or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
            or not os.environ.get("GZ_PARTITION","").startswith("rm27_mission_preflight_")):
        parser.error("private f04 SITL launcher required")
    rclpy.init()
    node = Control(args.directory)
    executor=SingleThreadedExecutor() if node.stereo_delivery is not None else None
    if executor is not None:
        executor.add_node(node)
    try:
        return node.loop(executor)
    finally:
        if executor is not None:
            executor.remove_node(node)
            executor.shutdown()
            node.stereo_delivery.close()
        node.events.close()
        node.pressure_log.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
