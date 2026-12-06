"""RM27 mission decisions; input adapters own device evidence and actuation."""
from dataclasses import dataclass
import math

from relaunch_readiness import Ground, ground_action
from return_3m import AirborneReturn, Continuity, FlightSample


@dataclass(frozen=True)
class Frame:
    now: float                         # monotonic task clock
    start: bool | None = None          # None = unavailable, not a low level
    human_stop: bool = False           # independent source, never an inferred fault
    fresh: bool = False                # current FC status/land stream and matching timestamps
    armed: bool | None = None
    offboard: bool | None = None
    landed: bool | None = None
    contact: bool | None = None
    settled_contact: bool = False      # sustained contact + body at rest
    ground: Ground | None = None       # independently verified disarmed and stopped
    inhibited: bool = True             # unknown inhibits; includes power/drive/FC protection
    hard_failure: bool = False
    flip_clear: bool = False
    flip_result: str | None = None      # result comes from a fresh, correlated PX4 transaction
    pose: FlightSample | None = None
    pose_us: int = 0
    observation_us: int = 0            # live source clock, comparable to pose_us
    reference_ok: bool = False          # navigation and H-pad reference agree
    recovery_pose_ok: bool = False      # independently checked new-frame relocalization
    authority: bool = False             # ack + live Offboard + matching pose reference
    arm_accepted: bool = False
    outbound_reached: bool = False
    board_site: bool = False
    replan_ok: bool = False


@dataclass(frozen=True)
class Intent:
    phase: str
    kind: str = "NONE"
    why: str = ""
    position_ned: tuple | None = None
    yaw: float | None = None


class StartEdge:
    """A fresh low then high is required; a reconnect invalidates the edge."""

    def __init__(self, dwell=.15):
        self.dwell = dwell
        self.level = self.since = None
        self.low_qualified = False

    def update(self, now, signal):
        if signal is not True and signal is not False:
            self.__init__(self.dwell)
            return False
        if signal is not self.level or self.since is None:
            if self.level is False and signal is True:
                self.low_qualified = self.low_qualified or now-self.since >= self.dwell
            self.since = now
            self.level = signal
        elif now-self.since >= self.dwell:
            if signal is False:
                self.low_qualified = True
            elif self.low_qualified:
                self.low_qualified = False
                return True
        return False


class Mission:
    """One accepted Start; this process never resumes an earlier task after restart."""

    ACTIVE = frozenset(("LIFT", "OUTBOUND", "LAND", "RETURN", "HOLD"))
    TERMINAL = frozenset(("STOPPED", "HUMAN_STOP"))
    TIMEOUT = {"PREFLIGHT": 45., "ACQUIRE": 8., "ARMING": 4., "LIFT": 14.,
               "OUTBOUND": 180., "LAND": 45., "GROUND": 25., "FLIP": 14.,
               "RECOVER_POSITION": 45., "FAULT_WAIT_GROUND": 60.}

    def __init__(self, pad_ne=None, *, lift_m=1.2, max_recoveries=2, max_flip_attempts=1):
        if (pad_ne is not None and (len(pad_ne) != 2 or not all(map(math.isfinite, pad_ne)))
                or not .95 <= lift_m <= 1.65 or type(max_recoveries) is not int or max_recoveries < 0
                or type(max_flip_attempts) is not int or max_flip_attempts < 0):
            raise ValueError("invalid mission bounds or surveyed pad reference")
        self.pad_ne = None if pad_ne is None else tuple(pad_ne)
        self.lift_m = lift_m
        self.max_recoveries, self.max_flip_attempts = max_recoveries, max_flip_attempts
        self.phase = "WAIT_START"
        self.since = self.previous = None
        self.start = StartEdge()
        self.authorized = False
        self.recoveries = self.flips = 0
        self.board_completed = self.airborne_seen = False
        self.disarm_requested = False
        self.recovery = False
        self.resume = None
        self.recovery_after_us = 0
        self.reason = "waiting_for_start"
        self.origin = self.yaw0 = self.epoch = self.return_leg = None
        self.lift_window = Continuity()
        self.flip_seen_active = False
        self.prepared = False

    def move(self, f, phase, why=""):
        self.phase, self.since, self.reason = phase, f.now, why

    def output(self, kind="NONE", position=None, yaw=None):
        return Intent(self.phase, kind, self.reason, position, yaw)

    def stop(self, f, why, *, human=False):
        self.authorized = False
        self.move(f, "HUMAN_STOP" if human else "STOPPED", why)
        # Human stop is already applied by the independent path. This withdraws
        # mission output and does not impersonate a remote kill switch.
        return self.output("RELINQUISH")

    @staticmethod
    def on_ground(f):
        return (f.fresh and f.landed is True and f.contact is True
                and f.settled_contact is True)

    @staticmethod
    def valid_pose(f):
        p = f.pose
        return (f.fresh and f.reference_ok and p is not None and p.healthy is True
                and p.height_confirmed is True and p.clearance_confirmed is True
                and p.armed is f.armed and p.landed is f.landed and p.ground_contact is f.contact
                and bool(p.epoch) and type(f.pose_us) is int and type(f.observation_us) is int
                and f.pose_us > 0 and 0 <= f.observation_us - f.pose_us <= 200_000
                and len(p.ned_m) == len(p.velocity_ned_m_s) == 3
                and all(map(math.isfinite, (*p.ned_m, *p.velocity_ned_m_s,
                                            p.yaw_rad, p.yaw_rate_rad_s, p.sim_s))))

    def ground_kind(self, f):
        if not self.on_ground(f) or f.armed is not False or f.offboard is not False or f.ground is None:
            return "UNCONFIRMED"
        return ground_action(f.ground)

    def prepare(self, f):
        self.prepared = True
        self.origin, self.yaw0, self.epoch = tuple(f.pose.ned_m), f.pose.yaw_rad, f.pose.epoch
        self.airborne_seen = False
        self.lift_window = Continuity()
        self.return_leg = None
        self.move(f, "ACQUIRE")
        return self.output("PRESTREAM", self.origin, self.yaw0)

    def fall(self, f, why):
        if not self.recovery or self.phase in self.ACTIVE or self.phase == "ARMING":
            if self.recoveries >= self.max_recoveries:
                return self.stop(f, "recovery_budget_exhausted")
            self.recoveries += 1
        self.recovery = True
        self.prepared = False
        self.resume = "RETURN" if self.board_completed and f.board_site else "OUTBOUND"
        self.recovery_after_us = max(self.recovery_after_us, f.observation_us, f.pose_us)
        self.disarm_requested = False
        self.flip_seen_active = False
        self.move(f, "GROUND" if self.on_ground(f) else "FAULT_WAIT_GROUND", why)
        return self.output("RELINQUISH")

    def step(self, f):
        if f.human_stop is True and self.phase != "HUMAN_STOP":
            return self.stop(f, "human_stop", human=True)
        if self.phase in self.TERMINAL:
            return self.output()
        if (not math.isfinite(f.now) or self.previous is not None and f.now < self.previous):
            return self.stop(f, "task_clock_invalid")
        self.previous = f.now

        if self.phase == "WAIT_START":
            if not self.start.update(f.now, f.start):
                return self.output()
            self.authorized = True
            self.move(f, "PREFLIGHT", "preflight_observations_missing")

        if f.hard_failure is True:
            return self.stop(f, "unrecoverable_flight_or_drive_fault")

        limit = self.TIMEOUT.get(self.phase)
        if limit is not None and f.now-self.since > limit:
            if self.phase in self.ACTIVE or self.phase == "ARMING":
                return self.fall(f, f"{self.phase.lower()}_timeout")
            return self.stop(f, f"{self.phase.lower()}_timeout")

        if self.phase == "PREFLIGHT":
            if (self.ground_kind(f) == "SKIP_FLIP" and f.inhibited is False
                    and self.pad_ne is not None and self.valid_pose(f)):
                return self.prepare(f)
            return self.output()

        if self.phase in ("ACQUIRE", "ARMING"):
            if (f.inhibited is not False or not self.valid_pose(f) or f.pose.epoch != self.epoch
                    or not self.on_ground(f)):
                return self.fall(f, "lost_prearm_evidence") if f.armed is not False else self.stop(f, "lost_prearm_evidence")
            if self.phase == "ACQUIRE":
                if f.armed is not False:
                    return self.fall(f, "unexpected_arm")
                if f.offboard is True and f.authority is True:
                    self.move(f, "ARMING")
                    return self.output("ARM", self.origin, self.yaw0)
                return self.output("PRESTREAM", self.origin, self.yaw0)
            if not (f.offboard is True and f.authority is True):
                return self.fall(f, "arm_authority_lost")
            if f.armed is True and f.arm_accepted is True:
                self.move(f, "LIFT")
            else:
                return self.output("HOLD_SETPOINT", self.origin, self.yaw0)

        if self.phase in self.ACTIVE:
            if self.on_ground(f) and (self.airborne_seen or self.phase != "LIFT"):
                if self.phase == "LAND" and f.board_site is True:
                    self.board_completed = self.recovery = True
                    self.resume = "RETURN"
                    self.recovery_after_us = max(self.recovery_after_us, f.observation_us, f.pose_us)
                    self.disarm_requested = False
                    self.flip_seen_active = False
                    self.move(f, "GROUND", "planned_board_landing")
                    return self.output("RELINQUISH")
                return self.fall(f, "unplanned_ground_contact")
            if self.phase in ("OUTBOUND", "RETURN", "HOLD") and (f.contact is True or f.landed is True):
                return self.fall(f, "contact_detected_awaiting_settle")
            if (f.armed is not True or f.offboard is not True or f.authority is not True
                    or f.inhibited is not False or not self.valid_pose(f) or f.pose.epoch != self.epoch):
                return self.fall(f, "flight_feedback_or_authority_lost")
            p = f.pose
            airborne = f.landed is False and f.contact is False
            self.airborne_seen |= airborne
            if self.phase == "LIFT":
                target = (*self.origin[:2], self.origin[2]-self.lift_m)
                settled = (airborne and abs(p.ned_m[2]-target[2]) <= .20
                           and math.dist(p.ned_m[:2], self.origin[:2]) <= .25
                           and math.hypot(*p.velocity_ned_m_s) <= .20)
                if self.resume == "RETURN":
                    if math.dist(p.ned_m[:2], self.origin[:2]) > .25:
                        return self.fall(f, "left_vertical_relaunch_envelope")
                    if self.return_leg is None:
                        self.return_leg = AirborneReturn(self.pad_ne, self.origin[2], self.epoch)
                    step = self.return_leg.update(p)
                    if step == "ABORTED":
                        return self.fall(f, self.return_leg.reason)
                    if step == "FACE_HPAD":
                        self.move(f, "RETURN")
                        return self.output("FACE_HPAD", self.return_leg.turn_origin, self.return_leg.turn_target)
                elif self.lift_window.update(p.sim_s, self.epoch, settled, 1.5):
                    self.move(f, "OUTBOUND")
                    return self.output("FOLLOW_BOARD_ROUTE")
                return self.output("CLIMB", target, self.yaw0)
            if self.phase == "OUTBOUND":
                if f.outbound_reached is True and f.board_site is True and airborne:
                    self.move(f, "LAND")
                    return self.output("DESCEND_AT_BOARD")
                return self.output("FOLLOW_BOARD_ROUTE")
            if self.phase == "LAND":
                return self.output("DESCEND_AT_BOARD")
            if self.phase == "RETURN":
                stage = self.return_leg.update(p)
                if stage == "ABORTED":
                    return self.fall(f, self.return_leg.reason)
                if stage == "FACE_HPAD":
                    return self.output(stage, self.return_leg.turn_origin, self.return_leg.turn_target)
                if stage == "HOLD_COMPLETE":
                    self.move(f, "HOLD", "return_distance_and_hold_confirmed")
                return self.output("RETURN_TARGET", self.return_leg.leg.target, self.return_leg.leg.yaw)
            return self.output("RETURN_TARGET", self.return_leg.leg.target, self.return_leg.leg.yaw)

        if self.phase == "FAULT_WAIT_GROUND":
            if self.on_ground(f):
                self.move(f, "GROUND", self.reason)
            return self.output("RELINQUISH")

        if self.phase == "GROUND":
            if not self.on_ground(f):
                return self.output("RELINQUISH")
            if f.armed is True:
                if not self.disarm_requested:
                    self.disarm_requested = True
                    return self.output("DISARM_ON_GROUND")
                return self.output("RELINQUISH")
            if f.offboard is True:
                return self.output("RELINQUISH")
            kind = self.ground_kind(f)
            if kind == "INHIBIT_INTERMEDIATE_TILT":
                return self.stop(f, "unsupported_ground_tilt")
            if kind == "FLIP_REQUIRED" and f.flip_clear is True and f.inhibited is False:
                if self.flips >= self.max_flip_attempts:
                    return self.stop(f, "flip_budget_exhausted")
                # Never consume a latched result belonging to an earlier request.
                if f.flip_result is None:
                    self.flips += 1
                    self.move(f, "FLIP")
                    return self.output("REQUEST_GROUND_FLIP")
            if kind == "SKIP_FLIP":
                self.recovery_after_us = max(self.recovery_after_us, f.observation_us, f.pose_us)
                self.move(f, "RECOVER_POSITION")
                return self.output("CHECK_RELOCALIZATION")
            return self.output()

        if self.phase == "FLIP":
            if not f.fresh:
                return self.stop(f, "flip_feedback_lost")
            if f.offboard is True or f.flip_result == "FAILED":
                return self.stop(f, "flip_failed_or_conflicting_authority")
            if f.flip_result == "ACTIVE":
                self.flip_seen_active = True
            if (self.flip_seen_active and f.flip_result == "DONE"
                    and self.ground_kind(f) == "SKIP_FLIP"):
                self.recovery_after_us = max(self.recovery_after_us, f.observation_us, f.pose_us)
                self.move(f, "RECOVER_POSITION")
                return self.output("CHECK_RELOCALIZATION")
            return self.output()

        if self.phase == "RECOVER_POSITION":
            if (self.ground_kind(f) != "SKIP_FLIP" or not self.valid_pose(f)
                    or f.inhibited is not False or f.pose_us <= self.recovery_after_us
                    or f.recovery_pose_ok is not True):
                return self.output("CHECK_RELOCALIZATION")
            if (self.resume == "RETURN" and f.board_site is not True):
                self.resume = "OUTBOUND"
            if self.resume != "RETURN" and f.replan_ok is not True:
                return self.output("CHECK_RELOCALIZATION")
            return self.prepare(f)

        raise RuntimeError(f"unhandled mission phase: {self.phase}")
