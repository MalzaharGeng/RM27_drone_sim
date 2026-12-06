"""Independent geometry and heading/motion acceptance for the 3 m SITL leg."""
from dataclasses import dataclass
import json
import math
from pathlib import Path


@dataclass(frozen=True)
class Criteria:
    distance_m: float = 3.0
    along_error_m: float = .20
    cross_error_m: float = .25
    height_error_m: float = .20
    yaw_error_deg: float = 10.0
    airborne_settle_s: float = 1.5
    face_s: float = 1.0
    max_speed_m_s: float = .20
    hold_s: float = 2.0
    max_sample_gap_s: float = .12
    relaunch_timeout_s: float = 14.0
    face_timeout_s: float = 31.0
    translation_timeout_s: float = 30.0


LIMITS = Criteria(**json.loads(Path(__file__).with_name("return_acceptance.json").read_text()))


def heading_error(target, yaw):
    if not all(map(math.isfinite, (target, yaw))):
        raise ValueError("nonfinite heading")
    return math.remainder(target-yaw, math.tau)


def heading_to_pad(position_ne, pad_ne):
    if len(position_ne) != 2 or len(pad_ne) != 2 or not all(map(math.isfinite, (*position_ne, *pad_ne))):
        raise ValueError("a finite shared NED horizontal reference is required")
    n, e = (h-p for h, p in zip(pad_ne, position_ne))
    if math.hypot(n, e) <= LIMITS.distance_m + LIMITS.along_error_m:
        raise ValueError("insufficient distance before the H pad")
    return math.atan2(e, n)


@dataclass(frozen=True)
class Leg:
    start_ned_m: tuple
    pad_ne_m: tuple

    def __post_init__(self):
        if len(self.start_ned_m) != 3 or not all(map(math.isfinite, self.start_ned_m)):
            raise ValueError("finite start NED required")
        heading_to_pad(self.start_ned_m[:2], self.pad_ne_m)

    @property
    def yaw(self):
        return heading_to_pad(self.start_ned_m[:2], self.pad_ne_m)

    @property
    def unit(self):
        return (math.cos(self.yaw), math.sin(self.yaw))

    @property
    def target(self):
        n, e, down = self.start_ned_m
        dn, de = self.unit
        return (n+LIMITS.distance_m*dn, e+LIMITS.distance_m*de, down)

    def projection(self, ned):
        n, e = (ned[i]-self.start_ned_m[i] for i in (0, 1))
        dn, de = self.unit
        return (n*dn+e*de, -n*de+e*dn)

    def at_target(self, ned, yaw, velocity_ned):
        if len(ned) != 3 or len(velocity_ned) != 3 or not all(map(math.isfinite, (*ned, yaw, *velocity_ned))):
            return False
        along, cross = self.projection(ned)
        return (abs(along-LIMITS.distance_m) <= LIMITS.along_error_m
                and abs(cross) <= LIMITS.cross_error_m
                and abs(ned[2]-self.start_ned_m[2]) <= LIMITS.height_error_m
                and abs(heading_error(self.yaw, yaw)) <= math.radians(LIMITS.yaw_error_deg)
                and math.hypot(*velocity_ned) <= LIMITS.max_speed_m_s)


class Continuity:
    """A sim-clock window cannot cross an epoch change, gap or bad sample."""
    def __init__(self):
        self.previous = self.since = self.epoch = None

    def update(self, sim_s, epoch, ok, seconds):
        if self.previous is not None and sim_s == self.previous and self.epoch == epoch and ok:
            return False
        if (not ok or not math.isfinite(sim_s) or epoch is None or self.previous is None
                or not 0 < sim_s-self.previous <= LIMITS.max_sample_gap_s or self.epoch != epoch):
            self.since = None
        self.previous, self.epoch = sim_s, epoch
        if not ok or not math.isfinite(sim_s) or epoch is None:
            return False
        if self.since is None:
            self.since = sim_s
        return sim_s-self.since >= seconds


@dataclass(frozen=True)
class FlightSample:
    """Fresh PX4/VIO feedback in the recovered NED frame; no sim truth."""
    sim_s: float
    epoch: tuple
    ned_m: tuple
    velocity_ned_m_s: tuple
    yaw_rad: float
    yaw_rate_rad_s: float
    armed: bool
    landed: bool
    ground_contact: bool
    healthy: bool
    height_confirmed: bool
    clearance_confirmed: bool


class AirborneReturn:
    """Stage eligibility only. It does not issue takeoff or yaw commands."""

    def __init__(self, pad_ne, ground_down, epoch):
        self.pad_ne = tuple(pad_ne)
        if len(self.pad_ne) != 2 or not all(map(math.isfinite, (*self.pad_ne, ground_down))) or not epoch:
            raise ValueError("missing stable ground height or H-pad reference")
        self.ground_down, self.epoch = ground_down, epoch
        self.stage = "RELAUNCH"
        self.reason = None
        self.turn_origin = self.turn_target = self.leg = None
        self.stage_since = self.previous = None
        self.window = Continuity()

    def abort(self, reason):
        self.reason, self.stage = reason, "ABORTED"
        self.turn_target = None
        return self.stage

    def update(self, s):
        if self.stage in ("ABORTED", "HOLD_COMPLETE"):
            return self.stage
        if (s.healthy is not True or s.epoch != self.epoch
                or len(s.ned_m) != 3 or len(s.velocity_ned_m_s) != 3
                or not all(map(math.isfinite, (s.sim_s, s.yaw_rad, s.yaw_rate_rad_s,
                                               *s.ned_m, *s.velocity_ned_m_s)))):
            return self.abort("navigation_reference_or_feedback_lost")
        if self.previous is not None and s.sim_s<self.previous:
            return self.abort("sim_clock_regressed")
        self.previous=s.sim_s
        if self.stage_since is None:
            self.stage_since=s.sim_s
        elapsed=s.sim_s-self.stage_since
        airborne = (s.armed is True and s.landed is False and s.ground_contact is False
                    and s.height_confirmed is True and s.clearance_confirmed is True
                    and .9 <= self.ground_down-s.ned_m[2] <= 1.85)
        speed = math.hypot(*s.velocity_ned_m_s)
        if self.stage == "RELAUNCH":
            if elapsed>LIMITS.relaunch_timeout_s:
                return self.abort("relaunch_not_airborne_and_stable")
            # No yaw target exists until continuous real climb and hover evidence.
            settled = airborne and speed <= LIMITS.max_speed_m_s and abs(s.velocity_ned_m_s[2]) <= .15
            if self.window.update(s.sim_s, s.epoch, settled, LIMITS.airborne_settle_s):
                try:
                    self.turn_target = heading_to_pad(s.ned_m[:2], self.pad_ne)
                except ValueError:
                    return self.abort("hpad_heading_not_available")
                self.turn_origin, self.stage = s.ned_m, "FACE_HPAD"
                self.stage_since = s.sim_s
                self.window = Continuity()
            return self.stage
        if not airborne:
            return self.abort("lost_airborne_height_or_clearance")
        if self.stage == "FACE_HPAD":
            if elapsed>LIMITS.face_timeout_s:
                return self.abort("hpad_heading_not_settled")
            if (math.dist(s.ned_m[:2], self.turn_origin[:2]) > LIMITS.cross_error_m
                    or abs(s.ned_m[2]-self.turn_origin[2]) > LIMITS.height_error_m):
                return self.abort("left_turn_hover_envelope")
            try:
                desired = heading_to_pad(s.ned_m[:2], self.pad_ne)
            except ValueError:
                return self.abort("hpad_heading_not_available")
            self.turn_target = desired
            stable = (abs(heading_error(desired, s.yaw_rad)) <= math.radians(LIMITS.yaw_error_deg)
                      and abs(s.yaw_rate_rad_s) <= math.radians(10)
                      and speed <= LIMITS.max_speed_m_s)
            if self.window.update(s.sim_s, s.epoch, stable, LIMITS.face_s):
                self.leg = Leg(tuple(s.ned_m), self.pad_ne)
                self.stage = "RETURN_3M"
                self.stage_since = s.sim_s
                self.window = Continuity()
        elif self.stage == "RETURN_3M":
            if elapsed>LIMITS.translation_timeout_s:
                return self.abort("along_track_or_hover_timeout")
            along, cross = self.leg.projection(s.ned_m)
            if (abs(cross) > LIMITS.cross_error_m or along < -LIMITS.along_error_m
                    or along > LIMITS.distance_m+LIMITS.along_error_m
                    or abs(s.ned_m[2]-self.leg.start_ned_m[2]) > LIMITS.height_error_m
                    or abs(heading_error(self.leg.yaw, s.yaw_rad)) > math.radians(LIMITS.yaw_error_deg)):
                return self.abort("left_3m_flight_envelope")
            if self.window.update(s.sim_s, s.epoch, self.leg.at_target(s.ned_m, s.yaw_rad, s.velocity_ned_m_s),
                                  LIMITS.hold_s):
                self.stage = "HOLD_COMPLETE"
        return self.stage
