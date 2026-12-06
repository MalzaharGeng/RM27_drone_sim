"""Observe real tag, stereo and pressure timestamps in a disarmed f04 SITL run."""
import argparse
from collections import deque, Counter
import json
import math
import os
from pathlib import Path
import statistics
import time

from geometry_msgs.msg import PoseStamped
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import FluidPressure
from std_msgs.msg import Int32
import rclpy

from bootstrap_reference import HpadAlignment, StereoPose, Survey, rotation
from direct_preflight_sitl import Preflight
from pressure_height import pressure_height_m


def us(stamp):
    return stamp.sec*1_000_000 + stamp.nanosec//1000


class Observe(Preflight):
    def __init__(self, directory):
        super().__init__()
        self.directory = directory
        self.poses, self.pressures, self.attitudes = (deque(maxlen=220) for _ in range(3))
        self.tracking = None
        self.pairs = []
        self.reject = Counter()
        self.tag_last = 0
        self.alignment = None
        self.alignment_epoch = None
        self.stereo_source_epoch = None
        self.stereo_received = None
        self.stereo_bad_order = 0
        if os.getenv("RM27_F04_STAGE1") == "1":
            self.stereo_delivery = (directory/"stereo_delivery.jsonl").open("x",buffering=1)
            qos = QoSProfile(depth=1, reliability=qos_profile_sensor_data.reliability)
            self.create_subscription(PoseStamped, "/rm27/bootstrap/stereo_pose", self.recv_pose_timed, qos)
        else:
            self.stereo_delivery = None
            self.create_subscription(PoseStamped, "/rm27/bootstrap/stereo_pose", self.recv_pose, qos_profile_sensor_data)
        self.create_subscription(Int32, "/rm27/bootstrap/tracking_state", self.recv_state, qos_profile_sensor_data)
        topics = json.loads((directory/"bridge_topics.json").read_text())
        self.create_subscription(FluidPressure, topics["pressure"], self.recv_pressure, qos_profile_sensor_data)

    def recv(self, name, msg):
        super().recv(name, msg)
        if name == "attitude" and msg.timestamp_sample > 0:
            self.attitudes.append((int(msg.timestamp_sample), tuple(msg.q), int(msg.quat_reset_counter)))

    def recv_pose_timed(self, msg, info):
        old = self.poses[-1] if self.poses else None
        self.recv_pose(msg)
        self.stereo_delivery.write(json.dumps(dict(
            exposure_us=us(msg.header.stamp), frame=msg.header.frame_id,
            publish_wall_ns=info["source_timestamp"], dds_rx_wall_ns=info["received_timestamp"],
            callback_wall_us=time.time_ns()//1000, callback_mono_s=time.monotonic(),
            sim_s=self.clock[0] if self.clock else None,
            accepted=bool(self.poses and self.poses[-1] is not old)))+"\n")

    def recv_pose(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        frame = msg.header.frame_id
        if frame == "slam_world" or frame.startswith("slam_world/"):
            try:
                epoch = tuple(int(e) for e in frame.split("/")[1:]) if frame != "slam_world" else ()
            except ValueError:
                return
            if len(epoch) not in (0,3):
                return
            if self.stereo_source_epoch is not None and epoch != self.stereo_source_epoch:
                self.poses.clear()
            self.stereo_source_epoch = epoch
            t = us(msg.header.stamp)
            if t > 0 and (not self.poses or t > self.poses[-1].sample_us):
                self.stereo_received = time.monotonic()
                self.poses.append(StereoPose(t, (p.x,p.y,p.z), (q.w,q.x,q.y,q.z)))
                self.counts["stereo_pose"] = self.counts.get("stereo_pose", 0)+1
            elif self.poses and t < self.poses[-1].sample_us:
                self.stereo_bad_order += 1

    def recv_state(self, msg):
        self.tracking = (int(msg.data),time.monotonic())

    def recv_pressure(self, msg):
        t,p = us(msg.header.stamp),float(msg.fluid_pressure)
        if t > 0 and 70_000 < p < 120_000 and (not self.pressures or t > self.pressures[-1][0]):
            self.pressures.append((t,p))
            self.counts["pressure"] = self.counts.get("pressure",0)+1

    def pair(self):
        try:
            row = json.loads((self.directory/"tag_pose.json").read_text())
        except (OSError, ValueError):
            return
        t,w = row.get("exposure_us",0), row.get("capture_wall_us")
        if t <= self.tag_last or not w or row.get("frame") != "hpad_survey_ENU":
            return
        if not (self.poses and self.pressures and self.attitudes and self.clock):
            return
        # The tag observer receives independently from Gazebo. Both it and the
        # stereo/pressure topics use exposure time; PX4 attitude uses host time.
        p = min(self.poses,key=lambda p:abs(p.sample_us-t))
        h = min(self.pressures,key=lambda x:abs(x[0]-t))
        a = min(self.attitudes,key=lambda x:abs(x[0]-w))
        if self.poses[-1].sample_us < t or self.pressures[-1][0] < t or self.attitudes[-1][0] < w:
            return
        self.tag_last = t
        if not -.02 <= self.clock[0]-t/1e6 <= .40:
            self.reject["tag_age"] += 1
            return
        if abs(p.sample_us-t)>60_000 or abs(h[0]-t)>35_000 or abs(a[0]-w)>25_000 or a[2]!=row["epoch"]:
            self.reject["sync_or_epoch"] += 1
            return
        if not self.tracking or self.tracking[0] != 2 or time.monotonic()-self.tracking[1] > .3:
            self.reject["not_tracking"] += 1
            return
        try:
            R = rotation(a[1])  # FRD in NED: the Euler roll/pitch conversion to FLU in ENU reverses pitch.
            roll_frd = math.atan2(R[2,1],R[2,2])
            pitch_frd = math.asin(max(-1.,min(1.,-R[2,0])))
            survey = Survey(t,tuple(row["xyz"]),float(row["yaw"]))
            epoch = (self.stereo_source_epoch,a[2],self.clock[2])
            if self.alignment_epoch != epoch and not (self.directory/"hpad_pairs.json").exists():
                if self.alignment is not None:
                    self.pairs.clear()
                self.alignment = HpadAlignment(p,survey,level_roll_pitch=(roll_frd,-pitch_frd))
                self.alignment_epoch = epoch
            if self.alignment_epoch != epoch:
                return
            xyz = self.alignment.body_in_enu(p)
        except (KeyError, TypeError, ValueError):
            self.reject["invalid_pose"] += 1
            return
        self.pairs.append(dict(sim_us=t,stereo_skew_us=p.sample_us-t,pressure_skew_us=h[0]-t,
                               attitude_skew_us=a[0]-w,tag_camera=row["camera"],tag=survey.body_enu,
                               stereo=xyz,pressure_pa=h[1], attitude_epoch=a[2],
                               tag_yaw_enu=survey.body_yaw_enu, stereo_epoch=self.stereo_source_epoch,
                               px4_yaw_ned=math.atan2(R[1,0],R[0,0])))


def continuity(rows):
    runs = [[]]
    for row in rows:
        if runs[-1] and (row["sim_us"]-runs[-1][-1]["sim_us"]>260_000
                         or row["attitude_epoch"]!=runs[-1][-1]["attitude_epoch"]
                         or row.get("stereo_epoch")!=runs[-1][-1].get("stereo_epoch")):
            runs.append([])
        runs[-1].append(row)
    return max(runs,key=len)


def span(rows):
    return (rows[-1]["sim_us"]-rows[0]["sim_us"])/1e6 if rows else 0.


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--require-preflight", action="store_true")
    args = parser.parse_args()
    if (os.environ.get("ROS_DOMAIN_ID")!="63" or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE")!="LOCALHOST"
            or not os.environ.get("GZ_PARTITION","").startswith("rm27_mission_preflight_")):
        parser.error("private SITL wrapper required")
    rclpy.init()
    node = Observe(args.directory)
    try:
        deadline = time.monotonic()+35.
        preflight_pass = 0
        status_us = 0
        while time.monotonic() < deadline:
            rclpy.spin_once(node,timeout_sec=.04)
            node.pair()
            current = node.recent("status", time.monotonic(), 1.3)
            if current and current.timestamp > status_us:
                status_us = current.timestamp
                preflight_pass += int(current.pre_flight_checks_pass and not current.failsafe)
            if node.any_armed or (len(node.pairs)>=34 and span(continuity(node.pairs))>=3.
                                  and (preflight_pass >= 3 or not args.require_preflight)):
                break
        pairs = continuity(node.pairs)
        ref = statistics.median(v["pressure_pa"] for v in pairs) if pairs else None
        xy = [math.dist(v["tag"][:2],v["stereo"][:2]) for v in pairs]
        raw = [pressure_height_m(v["pressure_pa"],ref) for v in pairs]
        smooth = [statistics.mean(raw[i:i+5]) for i in range(max(0,len(raw)-4))]
        checks = dict(never_armed=not node.any_armed, synced_window=len(pairs)>=25 and span(pairs)>=3.,
                      horizontal_agreement=bool(xy and max(xy)<=.10),
                      pressure_samples=node.counts.get("pressure",0)>=50,
                      stable_filtered_pressure=bool(smooth and max(smooth)-min(smooth)<=.6),
                      stationary_confirmed=bool(node.land.item is not None and node.land.item.landed and node.land.item.contact))
        if args.require_preflight:
            checks["px4_preflight_clear"] = preflight_pass >= 3
        status = "PASS" if all(checks.values()) else "INCOMPLETE"
        report = dict(scope="stationary, read only; no flight publishers",status=status,checks=checks,
                      px4_preflight_pass_frames=preflight_pass, counts=node.counts,total_sync_pairs=len(node.pairs),longest_sync_s=span(pairs),rejected=dict(node.reject),max_horizontal_error_m=max(xy) if xy else None,
                      pressure_altitude_peak_to_peak_m=max(raw)-min(raw) if raw else None,
                      filtered_pressure_altitude_peak_to_peak_m=max(smooth)-min(smooth) if smooth else None,
                      pairs=pairs)
        (args.directory/"bootstrap_observation.json").write_text(json.dumps(report,indent=2)+"\n")
        print(status, checks, flush=True)
        return int(status!="PASS")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
