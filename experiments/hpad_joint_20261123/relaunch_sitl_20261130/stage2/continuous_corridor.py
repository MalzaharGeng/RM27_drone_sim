"""Brake, check position sources, and rejoin a surveyed SITL return leg."""
from dataclasses import dataclass
import math

# The normal tracker already reserves 55 mm inside the swept box. Preserve
# 30 mm of that reserve even during a recovery.
RECOVERY_MARGIN_M = .025
RESUME_MARGIN_M = .018
RECENTER_SETPOINT_M = .065
REJOIN_LIMIT_S = 8.
SOURCE_WAIT_S = 2.
SOURCE_WINDOW_US = 220_000
RESUME_DWELL_S = .40


def projection(leg, p):
    d = tuple(b-a for a,b in zip(leg.start,leg.end,strict=True))
    length2 = sum(x*x for x in d)
    frac = sum((x-a)*v for x,a,v in zip(p,leg.start,d,strict=True))/length2 if length2 else 0.
    f = min(1.,max(0.,frac))
    return tuple(a+f*v for a,v in zip(leg.start,d,strict=True))


def within(leg, p, margin=0.):
    xy,z = leg.error(p)
    return xy<=leg.limit+margin and z<=leg.vertical_limit+margin


@dataclass(frozen=True)
class CorridorDecision:
    action: str
    reason: str = ""
    target_enu: tuple | None = None


class CorridorRecovery:
    def __init__(self):
        self.started = self.segment = self.stable = None
        self.position_bad_since = None
        self.first_sample = self.last_sample = None
        self.sample_count = 0

    @property
    def active(self):
        return self.started is not None

    def step(self, *, sim, point, speed, leg, previous, agrees, source_us):
        candidates = (leg,) if previous is None else (leg,previous)
        inside = any(within(edge,point) for edge in candidates)
        if not self.active and inside:
            return CorridorDecision("TRACK")
        admissible = [edge for edge in candidates if within(edge,point,RECOVERY_MARGIN_M)]
        if not admissible:
            return CorridorDecision("STOP","return_outside_surveyed_corridor")
        if not self.active:
            self.started = sim
            self.segment = min(admissible,key=lambda edge:math.dist(point,projection(edge,point)))
        if sim-self.started > REJOIN_LIMIT_S:
            return CorridorDecision("STOP","return_corridor_recovery_timeout")

        if not agrees or source_us is None:
            self.first_sample = self.last_sample = self.stable = None
            self.sample_count = 0
            if self.position_bad_since is None:
                self.position_bad_since = sim
            if sim-self.position_bad_since > SOURCE_WAIT_S:
                return CorridorDecision("STOP","return_corridor_position_sources_disagree")
            return CorridorDecision("HOLD","checking_position_sources")
        if self.last_sample is None or not 0 <= source_us-self.last_sample <= SOURCE_WINDOW_US:
            self.first_sample = source_us
            self.last_sample = None
            self.sample_count = 0
            self.stable = None
        if source_us!=self.last_sample:
            self.last_sample = source_us
            self.sample_count += 1
        if self.sample_count<4 or source_us-self.first_sample<SOURCE_WINDOW_US:
            if self.position_bad_since is not None and sim-self.position_bad_since>SOURCE_WAIT_S:
                return CorridorDecision("STOP","return_corridor_position_sources_disagree")
            return CorridorDecision("HOLD","checking_position_sources")
        self.position_bad_since = None

        if self.segment not in admissible:
            self.segment = min(admissible,key=lambda edge:math.dist(point,projection(edge,point)))
            self.stable = None
        if any(within(edge,point,-RESUME_MARGIN_M) for edge in candidates):
            if speed <= .085:
                if self.stable is None:
                    self.stable = sim
                elif sim-self.stable >= RESUME_DWELL_S:
                    self.__init__()
                    return CorridorDecision("RESUME")
            else:
                self.stable = None
            return CorridorDecision("HOLD","settling_inside_corridor")

        self.stable = None
        if speed > .13:
            return CorridorDecision("HOLD","braking_before_correction")
        center = projection(self.segment,point)
        scale = min(1., RECENTER_SETPOINT_M/max(math.dist(center,point),1e-9))
        target = tuple(p+(c-p)*scale for p,c in zip(point,center,strict=True))
        return CorridorDecision("RECENTER",target_enu=target)
