"""Qualify a bounded near-pad wait while PX4 confirms contact."""

from dataclasses import dataclass
import math

AIRBORNE_FLARE_S = 5.5
CONTACT_WAIT_S = 12.0
ENTRY_DWELL_S = 0.35
MAX_SAMPLE_GAP_S = 0.15
SETTLED_DWELL_S = 0.36


@dataclass(frozen=True)
class ContactDecision:
    enter: bool = False
    failure: str = ""


class ContactWait:
    """Qualify entry from consecutive local samples; this policy cannot disarm."""

    def __init__(self):
        self.started = None
        self.entry_since = None
        self.last = None

    def deadline(self, sim, flare_started):
        if self.started is None and sim >= flare_started + AIRBORNE_FLARE_S:
            return "terminal_airborne_flare_timeout"
        if self.started is not None and sim >= self.started + CONTACT_WAIT_S:
            return "terminal_contact_confirmation_timeout"
        return ""

    def reset_entry(self):
        self.entry_since = None

    def update(self, sim, *, sample_us, height, xy_error_m, velocity, centered):
        heights = (height.fused_m, height.vision_m)
        if height.tag_m is not None:
            heights += (height.tag_m,)
        valid = (not height.reason
                 and all(h is not None and math.isfinite(h) for h in heights))
        speed_xy = math.hypot(*velocity[:2])
        speed_z = abs(velocity[2])
        if self.started is not None:
            # Leave room for measurement noise without following lateral drift.
            inside = (valid and all(-0.07 <= h <= 0.09 for h in heights)
                      and xy_error_m <= 0.065 and speed_xy <= 0.11 and speed_z <= 0.10)
            return ContactDecision(failure="" if inside else "terminal_contact_wait_outside_envelope")

        ready = (valid and centered and all(-0.045 <= h <= 0.05 for h in heights)
                 and xy_error_m <= 0.04 and speed_xy <= 0.05 and speed_z <= 0.045)
        if not ready or sample_us <= 0:
            self.reset_entry()
            return ContactDecision()
        if self.last is not None:
            previous_sim, previous_stamp = self.last
            if sim - previous_sim > MAX_SAMPLE_GAP_S or sample_us < previous_stamp:
                self.reset_entry()
            if sample_us <= previous_stamp:
                return ContactDecision()
        self.last = sim, sample_us
        if self.entry_since is None:
            self.entry_since = sim
        if sim < self.entry_since + ENTRY_DWELL_S:
            return ContactDecision()
        self.started = sim
        return ContactDecision(enter=True)
