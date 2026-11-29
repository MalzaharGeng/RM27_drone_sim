"""One launch, then finish with the existing pilot's LAND → LANDED → DONE."""
import importlib.util
import json
import math
import os
from pathlib import Path
import time

from pad_route import MAX_PAD_OFFSET_M

from pad_wait import pad_wait_active, wait_sticks


def main():
    lift_file = Path(__file__).resolve().parents[1] / "right_brake/r3/pilot.py"
    spec = importlib.util.spec_from_file_location("outbound_lift", lift_file)
    lift = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(lift)
    base = lift.mod.base.base
    use_pad_anchor = os.environ.get("OUTBOUND_USE_PAD_ANCHOR") == "1"
    wait_on_pad = os.environ.get("OUTBOUND_PAD_WAIT_HOLD") == "1"

    class OutboundPilot(lift.LiftPilot):
        def __init__(self, args):
            self.route_anchor_file = Path(args.log).parent / "outbound_route_anchor.json"
            self.pad_wait_logged = False
            self.pad_wait_last = -float("inf")
            super().__init__(args)

        def set_state(self, state):
            super().set_state(state)
            if not use_pad_anchor or state != "OFFBOARD_ARMED" or self.state != state:
                return
            now = time.monotonic()
            sample = self.latest_sample
            if (self.pad_anchor is None or sample is None or self.height is None
                    or not 0 <= now-sample[3] <= .2 or self.pad_epoch != sample[1]
                    or not all(map(math.isfinite, self.pad_anchor))
                    or math.dist(self.pad_anchor, sample[2][:2]) > MAX_PAD_OFFSET_M):
                return self.abort_exit(now, "outbound_survey_reference_unavailable")
            data = dict(pad_ne_m=list(self.pad_anchor), captured_mono_s=now,
                        resets=[sample[1][0], int(self.height.z_reset_counter), sample[1][1]])
            temp = self.route_anchor_file.with_suffix(".pending")
            try:
                temp.write_text(json.dumps(data) + "\n")
                temp.replace(self.route_anchor_file)
            except OSError:
                return self.abort_exit(now, "outbound_survey_reference_not_written")

        def step(self, now):
            super().step(now)
            if (not wait_on_pad
                    or not pad_wait_active(self.state, armed=self.armed,
                                           altitude=self.nav is not None and (self.nav >> 16) & 0xff == 2,
                                           stop_since=self.excite_stop_since,
                                           stop_reason=self.excite_stop_reason,
                                           vio_ready=self.vio_ready)
                    or self.clock_rx is None or not 0. <= now-self.clock_rx <= .20):
                return
            obs = self.observe_fused(now)
            sticks = wait_sticks(obs, self.clock_us)
            if sticks is not None:
                dr, dp = sticks
                self.ch1, self.ch2 = 1500 + dr, 1500 + dp
                if not self.pad_wait_logged:
                    self.get_logger().info("PAD_WAIT_HOLD active after excitation cap; throttle neutral")
                    self.pad_wait_logged = True
                if now - self.pad_wait_last >= .10:
                    self.pad_wait_last = now
                    self.record(now, "pad_hold_while_waiting_vio", obs, dr, dp, 1500, 1500)

    base.Pilot = OutboundPilot if wait_on_pad or use_pad_anchor else lift.LiftPilot
    return base.main()


if __name__ == "__main__":
    raise SystemExit(main())
