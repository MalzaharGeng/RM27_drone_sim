"""State contract for direct PX4 Offboard acquisition, without RC emulation."""
from dataclasses import dataclass
import math


AUTHORITY_AGE_S = .25
PRESTREAM_S = 1.2
REQUEST_TIMEOUT_S = 3.0
NAV_OFFBOARD = 14


@dataclass(frozen=True)
class AuthorityFeedback:
    now_s: float
    status_age_s: float
    nav_state: int
    armed: bool
    failsafe: bool
    reference: tuple
    feedback_ok: bool
    sample_us: int


class OffboardLease:
    """Only an existing mission controller can turn these decisions into writes."""

    def __init__(self, *, after_sample_us, reference, status_age_limit=AUTHORITY_AGE_S):
        if type(after_sample_us) is not int or after_sample_us < 0 or not reference or not 0 < status_age_limit <= 2.25:
            raise ValueError("new Offboard lease requires the active reference and a sample boundary")
        self.after = after_sample_us
        self.reference = reference
        self.status_age_limit = status_age_limit
        self.stage = "PRESTREAM"
        self.reason = None
        self.first = self.last = self.requested = None
        self.ack = False

    def revoke(self, reason):
        self.stage = "REVOKED"
        self.reason = reason
        return "RELEASE"

    def good(self, f):
        return (math.isfinite(f.now_s) and 0 <= f.status_age_s <= self.status_age_limit
                and f.reference == self.reference and f.feedback_ok is True and f.failsafe is False
                and type(f.sample_us) is int and f.sample_us > self.after)

    def on_mode_ack(self, *, accepting, received_s):
        if (self.stage == "WAIT_MODE" and math.isfinite(received_s)
                and self.requested <= received_s <= self.requested+REQUEST_TIMEOUT_S):
            if accepting is True:
                self.ack = True
            else:
                self.revoke("px4_denied_offboard")

    def update(self, f, *, neutral_published):
        if self.stage == "REVOKED":
            return "RELEASE"
        if not self.good(f):
            return self.revoke("position_or_authority_unhealthy")
        if self.last is not None and not 0 <= f.now_s-self.last <= AUTHORITY_AGE_S:
            return self.revoke("controller_tick_gap")
        self.last = f.now_s
        if self.stage == "PRESTREAM":
            if f.armed or f.nav_state == NAV_OFFBOARD:
                return self.revoke("prior_sortie_not_released")
            if neutral_published is not True:
                self.first = None
                return "PRESTREAM_NEUTRAL"
            if self.first is None:
                self.first = f.now_s
            if f.now_s-self.first >= PRESTREAM_S:
                self.requested = f.now_s
                self.stage = "WAIT_MODE"
                return "REQUEST_OFFBOARD"
            return "PRESTREAM_NEUTRAL"
        if self.stage == "WAIT_MODE":
            if f.armed or neutral_published is not True or f.now_s-self.requested > REQUEST_TIMEOUT_S:
                return self.revoke("offboard_request_not_confirmed")
            if self.ack and f.nav_state == NAV_OFFBOARD:
                self.stage = "OWNED"
                return "ALLOW_ARM_CHECKS"
            return "PRESTREAM_NEUTRAL"
        if f.nav_state != NAV_OFFBOARD:
            return self.revoke("px4_no_longer_offboard")
        return "OFFBOARD_OWNED"
