"""Quarantine discontinuous EV before PX4, preserving original samples and timestamps."""

from dataclasses import dataclass
import math

RAW_BASE = "/rm27/vio_guard/raw"
STATUS_TOPIC = "/rm27/vio_guard/status"
GUARD_NODE = "rm27_vio_continuity_guard"
QUARANTINE_S = .65
MAX_REFERENCE_GAP_S = .78
RESUME_MIN_US = 90_000


@dataclass(frozen=True)
class Sample:
    stamp: int
    epoch: int
    position: tuple
    velocity: tuple


@dataclass(frozen=True)
class Decision:
    action: str
    reason: str
    residual_m: float | None = None
    limit_m: float | None = None


class Continuity:
    def __init__(self):
        self.base = self.resume = self.blocked_at = None
        self.last_seen = 0
        self.recovery_count = 0
        self.failed = ""

    def unlocked(self, sample):
        self.base = sample
        self.last_seen = sample.stamp
        return Decision("PASS","bootstrap_passthrough")

    def compare(self, first, next_sample):
        dt = (next_sample.stamp-first.stamp)/1e6
        if not 0 < dt <= MAX_REFERENCE_GAP_S:
            return False,None,None
        predicted = tuple(p+.5*(v+w)*dt for p,v,w in
                          zip(first.position,first.velocity,next_sample.velocity,strict=True))
        residual = math.dist(predicted,next_sample.position)
        # Use exposure time, not transport cadence. Bound the radius even
        # when quarantining consecutive samples, so a new offset cannot
        # silently become the reference after a long interval.
        limit = min(.12,.065+.20*dt+.35*dt**2)
        return residual<=limit,residual,limit

    def step(self, sample, now, *, active):
        if not active:
            return self.unlocked(sample)
        if self.failed:
            return Decision("LOCKED",self.failed)
        if self.base is None or sample.epoch!=self.base.epoch:
            self.failed = "unguarded_reference" if self.base is None else "reset_counter_changed"
        elif self.blocked_at is not None and now-self.blocked_at>=QUARANTINE_S:
            self.failed = "continuity_recovery_timeout"
        if self.failed:
            return Decision("LOCKED",self.failed)

        valid = (sample.stamp > self.last_seen and
                 all(map(math.isfinite,(*sample.position,*sample.velocity))))
        if sample.stamp > self.last_seen:
            self.last_seen = sample.stamp
        matches,residual,limit = self.compare(self.base,sample) if valid else (False,None,None)
        if not matches:
            if self.blocked_at is None:
                self.blocked_at = now
            self.resume = None
            self.recovery_count = 0
            return Decision("HOLD","position_velocity_discontinuity" if valid else "invalid_sample",residual,limit)
        if self.blocked_at is not None:
            if self.resume is None or not self.compare(self.resume,sample)[0]:
                self.resume = sample
                self.recovery_count = 0
            self.recovery_count += 1
            if self.recovery_count<3 or sample.stamp-self.resume.stamp<RESUME_MIN_US:
                return Decision("HOLD","requalifying_original_reference",residual,limit)
            self.blocked_at = self.resume = None
            self.base = sample
            return Decision("PASS","original_reference_requalified",residual,limit)
        self.base = sample
        return Decision("PASS","continuous",residual,limit)


def main():
    import argparse
    import json
    import os
    import signal
    from pathlib import Path
    import time

    from px4_msgs.msg import VehicleOdometry
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory",type=Path)
    args = parser.parse_args()
    if (os.getenv("ROS_DOMAIN_ID")!="63" or os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE")!="LOCALHOST"
            or os.getenv("GZ_PARTITION")!="rm27_mission_preflight_"+args.directory.name
            or os.getenv("RM27_VIO_CONTINUITY_GUARD")!="1"):
        parser.error("isolated continuous SITL launcher required")
    version = getattr(VehicleOdometry,"MESSAGE_VERSION",0)
    suffix = f"_v{version}" if version else ""
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stopping = False

    def stop(_signum,_frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM,stop)
    node = rclpy.create_node(GUARD_NODE)
    qos = QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
    output = node.create_publisher(VehicleOdometry,"/fmu/in/vehicle_visual_odometry"+suffix,qos)
    status = node.create_publisher(String,STATUS_TOPIC,qos)
    marker = args.directory/"return_front_search"
    policy = Continuity()
    active = False
    with (args.directory/"vio_continuity.jsonl").open("x",buffering=1) as log:
        def on_sample(message):
            nonlocal active
            active = active or marker.is_file()
            sample = Sample(message.timestamp_sample,message.reset_counter,tuple(message.position),tuple(message.velocity))
            now = time.monotonic()
            decision = policy.step(sample,now,active=active)
            if decision.action=="PASS":
                output.publish(message)
            if active:
                row = dict(action=decision.action,reason=decision.reason,sample_us=sample.stamp,mono_s=now,
                           reset_counter=sample.epoch,residual_m=decision.residual_m,limit_m=decision.limit_m)
                payload = json.dumps(row,allow_nan=False)
                log.write(payload+"\n")
                status.publish(String(data=payload))
        node.create_subscription(VehicleOdometry,RAW_BASE+suffix,on_sample,qos)
        try:
            while rclpy.ok() and not stopping:
                rclpy.spin_once(node,timeout_sec=.10)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__=="__main__":
    main()
