"""Real telemetry only; the sole writable operation is RUN_PREARM_CHECKS."""
from collections import Counter
import csv
import json
import math
import os
from pathlib import Path
import secrets
import statistics
import subprocess
import sys
import time

from gz.msgs.actuators_pb2 import Actuators
from gz.msgs.clock_pb2 import Clock as GazeboClock
from gz.transport import Node as GzNode
from px4_msgs.msg import (EstimatorStatusFlags, TimesyncStatus, VehicleAngularVelocity,
                          VehicleCommand, VehicleCommandAck, VehicleControlMode, VehicleOdometry)
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import FluidPressure, Imu

from direct_offboard_probe import stamp, wire
from direct_preflight_sitl import Preflight
from offboard_lease import NAV_OFFBOARD
from relaunch_readiness import Ground, ground_action


def tilt_deg(q):
    q = tuple(q)
    if len(q) != 4 or not all(map(math.isfinite,q)) or not .98 <= (n := math.hypot(*q)) <= 1.02:
        return math.nan
    _,x,y,_ = (v/n for v in q)
    return math.degrees(math.acos(max(-1., min(1., 1-2*(x*x+y*y)))))


class GroundProbe(Preflight):
    def __init__(self, d):
        super().__init__()
        self.d = d
        self.log = (d/"telemetry.jsonl").open("x", buffering=1)
        self.motors = (d/"motor_speed.csv").open("x", buffering=1)
        self.motors.write("sim_us,wall_us,mono_s,m0,m1,m2,m3\n")
        self.gz_clock = self.motor = None
        self.motor_seq = self.zero_frames = self.invalid_motor = self.nonzero_motor = 0
        self.ground_since = self.ground_kind = self.request = self.response = None
        self.ground_records = {}
        self.rejections = Counter()
        self.pressures = []
        self.imu = self.pressure = self.ev_received = 0
        self.sync_samples = []
        self.source_comp = secrets.randbelow(70)+150
        self.gz = GzNode()
        assert self.gz.subscribe(GazeboClock,"/world/rm27_world/clock",self.native_clock)
        assert self.gz.subscribe(Actuators,"/Drone-Harrier/command/motor_speed",self.native_motor)
        paths = json.loads((d/"bridge_topics.json").read_text())
        self.create_subscription(Imu, paths["imu"], self.raw_imu, qos_profile_sensor_data)
        self.create_subscription(FluidPressure, paths["pressure"], self.raw_pressure, qos_profile_sensor_data)
        self.ev_topic = wire("/fmu/in/vehicle_visual_odometry",VehicleOdometry)
        self.create_subscription(VehicleOdometry, self.ev_topic, self.on_ev, qos_profile_sensor_data)
        for label, cls in (("angular_velocity",VehicleAngularVelocity),("control_mode",VehicleControlMode),
                           ("timesync_status",TimesyncStatus),("command_ack",VehicleCommandAck)):
            name = "vehicle_"+label if label != "timesync_status" else label
            callback = self.ack if label == "command_ack" else lambda m,k=label:self.recv(k,m)
            self.create_subscription(cls, wire("/fmu/out/"+name,cls), callback, qos_profile_sensor_data)
        self.cmd = self.create_publisher(VehicleCommand,wire("/fmu/in/vehicle_command",VehicleCommand),5)

    def event(self, kind, **kw):
        self.log.write(json.dumps(dict(event=kind, wall_us=stamp(), mono_s=time.monotonic(),
                                       sim_s=self.clock[0] if self.clock else None, **kw))+"\n")

    def native_clock(self, m):
        self.gz_clock = m.sim.sec*1_000_000+m.sim.nsec//1000

    def native_motor(self, m):
        vals = tuple(m.velocity)
        if len(vals) != 4 or not all(map(math.isfinite,vals)):
            self.invalid_motor += 1
            return
        now = time.monotonic()
        zero = max(map(abs,vals)) <= .001
        self.motor_seq += 1
        self.zero_frames += zero
        self.nonzero_motor += not zero
        self.motor = (now,zero)
        self.motors.write(",".join(map(str,(self.gz_clock,stamp(),now,*vals)))+"\n")

    def raw_imu(self, m):
        a,w = m.linear_acceleration,m.angular_velocity
        t = m.header.stamp.sec*1_000_000+m.header.stamp.nanosec//1000
        self.imu += 1
        self.event("imu",exposure_us=t, acceleration=[a.x,a.y,a.z], angular_velocity=[w.x,w.y,w.z])

    def raw_pressure(self, m):
        t = m.header.stamp.sec*1_000_000+m.header.stamp.nanosec//1000
        self.pressure += 1
        self.event("pressure",exposure_us=t, pressure_pa=m.fluid_pressure)
        if 70_000 < m.fluid_pressure < 120_000:
            self.pressures.append((t, m.fluid_pressure))

    def on_ev(self, m):
        self.ev_received += 1
        self.event("visual_odometry_to_px4",source_us=m.timestamp,sample_us=m.timestamp_sample)

    def recv_health(self, m):
        previous = self.health
        super().recv_health(m)
        if self.health is not previous:
            self.event("vio", data=self.health[0])

    def recv(self, name, m):
        freshness_us = stamp()-int(m.timestamp)
        if not -100_000 <= freshness_us <= 420_000:
            return
        previous = self.samples.get(name)
        super().recv(name,m)
        if previous is self.samples.get(name):
            return
        fields = {
            "attitude": ("q","quat_reset_counter","timestamp_sample"),
            "angular_velocity": ("xyz","timestamp_sample"),
            "status": ("arming_state","nav_state","pre_flight_checks_pass","failsafe","gcs_connection_lost"),
            "control_mode": ("flag_control_offboard_enabled","flag_control_position_enabled"),
            "land_detected": ("landed","ground_contact","freefall","has_low_throttle","rotational_movement",
                              "horizontal_movement","vertical_movement"),
            "local_position": ("x","y","z","vx","vy","vz","xy_valid","z_valid","v_xy_valid","v_z_valid",
                               "heading_good_for_control","xy_reset_counter","z_reset_counter","heading_reset_counter"),
            "estimator_status_flags": ("cs_ev_pos","cs_ev_vel","cs_ev_hgt"),
            "timesync_status": ("source_protocol","remote_timestamp","observed_offset","estimated_offset","round_trip_time"),
        }[name]
        row = {k:([float(i) for i in v] if k in ("q","xyz") else v) for k in fields if (v:=getattr(m,k,None)) is not None}
        self.event(name, source_us=m.timestamp, transport_age_us=freshness_us, **row)
        if name == "timesync_status" and "round_trip_time" in row:
            self.sync_samples.append(row)

    def ack(self, msg):
        if (self.request and self.response is None and msg.command==VehicleCommand.VEHICLE_CMD_RUN_PREARM_CHECKS
                and (msg.target_system,msg.target_component)==(245,self.source_comp)
                and self.request-100_000<=msg.timestamp<=stamp()+100_000):
            self.response = dict(source_us=msg.timestamp,result=msg.result)
            self.event("ack",**self.response)

    def ground(self, now):
        c = self.clock
        if c is None or c[2] != 0:
            self.rejections["clock"] += 1
            return None
        status = self.recent("status",now,1.55)
        ctrl = self.recent("control_mode",now,1.55)
        att = self.recent("attitude",now,.20)
        ang = self.recent("angular_velocity",now,.20)
        lease = self.land.current(now_sim_s=c[0], now_wall_s=now, clock_received_wall_s=c[1], sim_epoch=c[2])
        land = self.recent("land_detected",now,2.8)
        missing = [name for name,value in zip(("status","control_mode","attitude","angular_velocity",
                                                "land_lease","land","motor"),(status,ctrl,att,ang,lease,land,self.motor))
                   if value is None]
        if missing:
            self.rejections.update(missing)
            return None
        if lease.source_us != land.timestamp:
            self.rejections["land_source_mismatch"] += 1
            return None
        if (status.failsafe or lease.freefall or land.rotational_movement or land.horizontal_movement
                or land.vertical_movement or not land.has_low_throttle):
            self.rejections["movement_or_failsafe"] += 1
            return None
        g = Ground(lease.landed,lease.contact,status.arming_state == status.ARMING_STATE_DISARMED,
                   status.nav_state != NAV_OFFBOARD and not ctrl.flag_control_offboard_enabled,
                   tilt_deg(att.q),math.degrees(math.hypot(*ang.xyz)),
                   self.motor[1] and 0 <= now-self.motor[0] <= .25,
                   now-self.samples["status"][1],now-self.samples["attitude"][1])
        action = ground_action(g)
        if action == "UNCONFIRMED":
            self.rejections["ground_action_unconfirmed"] += 1
            return None
        # Nothing except this node can own the command topic. No setpoint writers.
        writers = {n:self.count_publishers(n) for n,_ in self.get_topic_names_and_types()
                   if n.startswith("/fmu/in/") and any(k in n for k in ("command","control_mode","setpoint","actuator","manual"))}
        # XRCE advertises readers on the unused input topics. Only publishers
        # can compete for command or setpoint ownership.
        if {name:n for name,n in writers.items() if n} != {self.cmd.topic_name:1}:
            self.rejections["competing_writer"] += 1
            return None
        return action, g

    def check(self, now):
        sample = self.ground(now)
        if not sample:
            self.ground_since = self.ground_kind = None
            return
        kind, g = sample
        sim = self.clock[0]
        if kind != self.ground_kind:
            self.ground_since, self.ground_kind = sim, kind
        if sim-self.ground_since >= 1.5 and kind not in self.ground_records:
            record = dict(sim_s=sim,dwell_s=sim-self.ground_since,tilt_deg=g.tilt_deg,
                          angle_rate_deg_s=g.angle_rate_deg_s,zero_frames=self.zero_frames)
            self.ground_records[kind] = record
            self.event("qualified_ground", action=kind, **{k:v for k,v in record.items() if k != "sim_s"})
        if kind in ("SKIP_FLIP","FLIP_REQUIRED") and sim-self.ground_since >= 1.5 and self.request is None and self.cmd.get_subscription_count()==1:
            self.request = stamp()
            self.cmd.publish(VehicleCommand(timestamp=self.request,
                command=VehicleCommand.VEHICLE_CMD_RUN_PREARM_CHECKS,
                source_system=245,source_component=self.source_comp,target_system=1,target_component=1,
                from_external=True))
            self.event("request",action="RUN_PREARM_CHECKS",source_us=self.request,source_component=self.source_comp)


def main():
    d, wanted = Path(sys.argv[1]), int(sys.argv[2])
    assert os.environ.get("GZ_PARTITION", "").startswith("rm27_stage2_direct_f04_stage2_dry_")
    assert os.environ["PX4_PARAM_FLIP_EN"] == "0" and os.environ["PX4_PARAM_EKF2_EV_CTRL"] == "0"
    rclpy.init()
    node = GroundProbe(d)
    window = ""
    start = time.monotonic()
    try:
        while time.monotonic()-start < 42:
            rclpy.spin_once(node,timeout_sec=.025)
            now = time.monotonic()
            if node.any_armed or node.nonzero_motor or node.ev_received:
                break
            node.check(now)
            if not window and int(now-start)%2 == 0:
                raw = subprocess.run(["xwininfo","-root","-tree"],capture_output=True,text=True,timeout=2).stdout
                window = "\n".join(line for line in raw.splitlines() if '"ORB-SLAM3: Current Frame"' in line)
                if window:
                    (d/"viewer_window.txt").write_text(window+"\n")
            if (node.ground_records and node.response and node.health and window and node.imu>100
                    and node.clock and node.clock[0]-min(x["sim_s"] for x in node.ground_records.values())>=8):
                break
        rem = node.health[0] if node.health else None
        fresh_pairs = 0
        native = d/"native_stereo_rx.csv"
        if native.is_file():
            with native.open() as f:
                by_eye = {k:set() for k in ("left","right")}
                for row in csv.DictReader(f):
                    if row.get("eye") in by_eye and row.get("source_sim_us","").isdigit():
                        by_eye[row["eye"]].add(int(row["source_sim_us"]))
                fresh_pairs = len(by_eye["left"]&by_eye["right"])
        desired = "SKIP_FLIP" if wanted == 0 else "FLIP_REQUIRED"
        checks = dict(expected_fixture_pose_qualified=desired in node.ground_records,
                      continuous_zero=node.zero_frames>=100 and node.nonzero_motor==0 and node.invalid_motor==0,
                      never_armed=not node.any_armed,
                      prearm_diag_ack=bool(node.response and node.response["result"]==0),
                      live_sensors=node.imu>100 and node.pressure>25 and fresh_pairs>25,
                      visual_odometry_isolated=node.ev_received==0,
                      viewer=bool(window))
        (d/"preflight.json").write_text(json.dumps(dict(
            scope="disarmed preflight; no Start, mode/ARM or motor commands", verdict="PASS" if all(checks.values()) else "FAIL",
            checks=checks, ground=node.ground_records,ground_rejections=node.rejections,last_vio=rem,ack=node.response,zero_frames=node.zero_frames,
            nonzero_motor_frames=node.nonzero_motor,invalid_motor_frames=node.invalid_motor,counts=node.counts,
            fresh_stereo_pairs=fresh_pairs,imu=node.imu,pressure=node.pressure,vision_sent_to_px4=node.ev_received,
            pressure_median_pa=statistics.median(x[1] for x in node.pressures[-50:]) if node.pressures else None,
            timesync_samples=len(node.sync_samples), start_count=0, armed=node.any_armed,
            formal_powered_rounds=0),indent=2)+"\n")
        return int(not all(checks.values()))
    finally:
        # Process exits directly so Gazebo transport callbacks cannot outlive
        # the Python runtime during global C++ destruction.
        node.log.flush()
        node.motors.flush()


if __name__ == "__main__":
    os._exit(main())
