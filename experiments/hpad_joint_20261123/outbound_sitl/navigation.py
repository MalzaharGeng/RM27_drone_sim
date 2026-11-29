"""Fixed-route SITL navigation using the existing PX4 Offboard authority."""
import argparse
import json
import math
from pathlib import Path
import time

from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
import pilot_navigation_bt as bt
from pilot_navigation_boot import arguments

from config import profile


class Waypoint:
    def __init__(self, forward, right=0., down=0., dwell=0.):
        self.forward, self.right, self.down, self.dwell = forward, right, down, dwell
        self.since = self.started = self.last_sim = None

    def tick(self, bb, now):
        if self.started is None:
            self.started = now
        c, s = math.cos(bb.yaw), math.sin(bb.yaw)
        target = (bb.home[0] + c*self.forward - s*self.right,
                  bb.home[1] + s*self.forward + c*self.right, bb.home[2] + self.down)
        bb.target = target
        distance = math.dist(bb.sp, target)
        dt = min(.1, max(0., now - bb.last_tick))
        fraction = min(1., bb.args.speed * dt / distance) if distance else 1.
        bb.sp = tuple(a + fraction*(b-a) for a, b in zip(bb.sp, target))
        if now - self.started > 95.:
            raise RuntimeError("checkerboard_waypoint_timeout")
        inside = (math.dist(bb.sp, target) <= 1e-6 and math.dist(bb.pos, target) <= .15
                  and math.hypot(*bb.vel) <= .20)
        if not self.dwell:
            return bt.SUCCESS if inside else bt.RUNNING

        sim = bb.sim_seconds
        fresh = sim is not None and now - bb.clock_received <= .20
        if not inside or not fresh or (self.last_sim is not None and not 0 <= sim-self.last_sim <= .12):
            self.since = None
        self.last_sim = sim
        if inside and fresh:
            if self.since is None:
                self.since = sim
            if sim - self.since >= self.dwell:
                bb.get_logger().info(f"CHECKERBOARD_DWELL start_sim_s={self.since:.3f} end_sim_s={sim:.3f}")
                return bt.SUCCESS
        return bt.RUNNING


class OutboundNavigation(bt.SquareBT):
    def __init__(self, args, route):
        self.route = route
        self.sim_seconds = self.clock_received = None
        super().__init__(args)
        self.clock_subscription = self.create_subscription(Clock, "/clock", self.on_clock, qos_profile_sensor_data)

    def on_clock(self, msg):
        self.sim_seconds = msg.clock.sec + msg.clock.nanosec * 1e-9
        self.clock_received = time.monotonic()

    def make_tree(self, args):
        r = self.route
        a, x, f = (r[k] for k in ("initial_forward_m", "descend_at_forward_m", "forward_m"))
        y = r["right_m"] * (x-a) / (f-a)
        d = r["down_m"]
        return bt.Sequence([
            Waypoint(a), Waypoint(x, y), Waypoint(x, y, d),
            Waypoint(f, r["right_m"], d, r["dwell_sim_s"]), bt.Hold(),
        ])

    def altitude_reference(self):
        # The usual guard already runs here; compare against the descent
        # setpoint while retaining its existing error limit.
        return self.sp[2]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    cfg = parser.parse_args().config
    route = profile(cfg.parent / "outbound_profile.json")["route"]
    opts = arguments(json.loads(cfg.read_text())) + ["--log", str(cfg.parent / "bt/checkerboard.csv")]
    return bt.main(opts, lambda args: OutboundNavigation(args, route))


if __name__ == "__main__":
    raise SystemExit(main())
