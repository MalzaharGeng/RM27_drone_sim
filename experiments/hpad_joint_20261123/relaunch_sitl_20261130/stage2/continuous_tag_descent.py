"""Watch downhill Tag feedback in simulation time, separately from acquisition."""
from dataclasses import dataclass

FRAME_FRESH_US = 200_000
LOSS_TIMEOUT_US = 550_000
DESCENT_TIMEOUT_US = 30_000_000


@dataclass(frozen=True)
class DescentCheck:
    use_tag: bool = False
    reset_window: bool = False
    failure: str | None = None


class DescentWatch:
    def __init__(self, *, start_us, exposure_us):
        self.start_us = start_us
        self.last_us = exposure_us
        self.paused = False

    def check(self, *, now_us, exposure_us):
        """Use only an accepted current observation. A missed poll calls for a hold."""
        if now_us-self.start_us > DESCENT_TIMEOUT_US:
            return DescentCheck(failure="tag_flare_qualification_timeout")
        gap = now_us-self.last_us
        if gap > LOSS_TIMEOUT_US:
            return DescentCheck(failure="down_tag_observation_missing_or_stale")
        if (exposure_us is None or not self.last_us <= exposure_us <= now_us
                or now_us-exposure_us > FRAME_FRESH_US
                or (self.paused and exposure_us==self.last_us)):
            self.paused = True
            return DescentCheck(reset_window=gap > FRAME_FRESH_US)
        reset = exposure_us-self.last_us > FRAME_FRESH_US
        self.last_us = exposure_us
        self.paused = False
        return DescentCheck(use_tag=True,reset_window=reset)
