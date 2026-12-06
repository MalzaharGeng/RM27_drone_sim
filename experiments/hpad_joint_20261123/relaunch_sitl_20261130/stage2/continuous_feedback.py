"""Pair independent feedback streams after the f04 map reference is locked."""
from dataclasses import dataclass
import math

FLAG_RECEIPT_LIMIT_S = 2.65
FLAG_SIM_LIMIT_S = 1.28
HEALTH_RECEIPT_LIMIT_S = .58
HEALTH_FRAME_LIMIT_US = 530_000
EV_FRAME_LIMIT_US = 660_000
PAIR_SLACK_S = .24


@dataclass(frozen=True)
class Feedback:
    flags: tuple | None
    flag_rx_age: float
    flag_sim_age: float
    health_age: float
    health_frame_age_us: int
    tracking_ok: bool
    navigation_ok: bool
    veto: bool
    health_epoch: tuple
    expected_epoch: tuple
    local_valid: bool
    ev_current: bool
    agrees: bool


def decide(v):
    """Return whether to advance, hold briefly, or withdraw.

    No new navigation evidence is synthesized during a late advisory message.
    A bounded hold still requires the same epoch and actual recent EV and PX4
    position, with no received negative estimator or VIO result.
    """
    if v.veto:
        return "STOP", "vio_fault"
    if not v.expected_epoch:
        return "STOP", "reference_not_locked"
    if v.health_epoch and v.health_epoch != v.expected_epoch:
        return "STOP", "reference_changed"
    if v.flags != (True, True, True):
        return "STOP", "fusion_false_or_never_confirmed"
    if not v.local_valid or not v.ev_current:
        return "STOP", "position_or_ev_not_current"
    if not v.health_epoch:
        return "STOP", "reference_not_observed"
    if not v.tracking_ok or not v.navigation_ok:
        return "STOP", "vio_not_ready"
    if not (0<=v.flag_sim_age<=FLAG_SIM_LIMIT_S and 0<=v.health_age<=HEALTH_RECEIPT_LIMIT_S
            and -70_000<=v.health_frame_age_us
            and math.isfinite(v.flag_rx_age)):
        return "STOP", "feedback_no_longer_current"
    if v.flag_rx_age>FLAG_RECEIPT_LIMIT_S+PAIR_SLACK_S:
        return "STOP", "fusion_status_receipt_timeout"
    if v.health_frame_age_us>HEALTH_FRAME_LIMIT_US+round(PAIR_SLACK_S*1e6):
        return "STOP", "vio_health_exposure_timeout"
    if v.flag_rx_age>FLAG_RECEIPT_LIMIT_S or v.health_frame_age_us>HEALTH_FRAME_LIMIT_US:
        return ("HOLD", "waiting_for_matching_feedback") if v.agrees else ("STOP", "sources_disagree")
    return "GO", ""


class ReturnPositionHold:
    """Stop advancing on contradictory fixes; require distinct samples to resume."""

    def __init__(self):
        self.started = self.first_sample = self.last_sample = None
        self.count = 0

    def step(self, *, now, healthy, sample_us, speed):
        if self.started is None and not healthy:
            self.started = now
        if self.started is None:
            return "TRACK"
        if now-self.started >= .75:
            return "STOP"
        if not healthy or not sample_us:
            self.first_sample = self.last_sample = None
            self.count = 0
            return "HOLD"
        if self.last_sample is None or not 0<=sample_us-self.last_sample<=160_000:
            self.first_sample = sample_us
            self.last_sample = None
            self.count = 0
        if sample_us!=self.last_sample:
            self.count += 1
            self.last_sample = sample_us
        if self.count>=4 and sample_us-self.first_sample>=150_000 and speed<=.13:
            self.__init__()
            return "RESUME"
        return "HOLD"
