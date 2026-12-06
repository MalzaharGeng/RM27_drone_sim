"""Stage-two eligibility contracts. No ROS publishers and no truth input."""
from dataclasses import dataclass
import math
import sys
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from relaunch_readiness import Ground, ground_action, readiness


@dataclass(frozen=True)
class FlipFeedback:
    sim_s: float
    session: int
    actual_mode_active: bool
    reported_result: str
    motor_speed: tuple
    ground: Ground
    sample_fresh: bool
    inside_clearance: bool


class FlipInterlock:
    """Validate a single actual mode session, independent upright and return to zero."""
    def __init__(self, request_sim_s, deadline_sim_s):
        if not (math.isfinite(request_sim_s) and math.isfinite(deadline_sim_s)
                and 0 <= request_sim_s < deadline_sim_s):
            raise ValueError("invalid flip time budget")
        self.start, self.deadline = request_sim_s, deadline_sim_s
        self.session, self.last, self.zero_start = None, request_sim_s, None
        self.entered = self.drove = self.success = False
        self.state = "WAIT_MODE"

    def update(self, f):
        if self.state in ("FLIP_FAILED","FLIP_CONFIRMED"):
            return self.state
        motor_valid = len(f.motor_speed)==4 and all(map(math.isfinite,f.motor_speed))
        if (not f.sample_fresh or not f.inside_clearance or not motor_valid
                or not self.last <= f.sim_s <= self.deadline or f.ground.disarmed is not True
                or f.reported_result not in ("NONE","SUCCESS","FAILED")):
            self.state = "FLIP_FAILED"
            return self.state
        zero = max(map(abs,f.motor_speed)) <= .001
        gap = f.sim_s-self.last
        self.last = f.sim_s
        if f.session > 0:
            if self.session is None and f.actual_mode_active and f.sim_s>self.start:
                self.session = f.session
            elif self.session is not None and self.session != f.session:
                self.state = "FLIP_FAILED"
                return self.state
        self.entered |= f.actual_mode_active and self.session is not None
        self.drove |= self.entered and f.actual_mode_active and not zero
        if (not zero and not f.actual_mode_active) or (self.entered and f.reported_result=="FAILED"):
            self.state = "FLIP_FAILED"
        elif f.reported_result=="SUCCESS" and self.entered and self.drove and f.session==self.session:
            self.success = True
        if self.state=="FLIP_FAILED":
            return self.state
        if not f.actual_mode_active and self.entered and not self.success:
            self.state = "FLIP_FAILED"
        elif (self.success and not f.actual_mode_active and zero and
              ground_action(f.ground) == "SKIP_FLIP"):
            if self.zero_start is None or gap > .20:
                self.zero_start = f.sim_s
            if f.sim_s-self.zero_start >= 1.:
                self.state = "FLIP_CONFIRMED"
        else:
            self.zero_start = None
        return self.state


def can_arm(recovery, *, imu_initialized, viba2, same_map_and_calibration, within_ground_window):
    return (imu_initialized is True and viba2 is True and same_map_and_calibration is True
            and within_ground_window is True and readiness(recovery) == "")


def can_return(*, armed, actual_offboard, actual_position_control, stabilized_airborne, frame_current):
    return all(flag is True for flag in
               (armed,actual_offboard,actual_position_control,stabilized_airborne,frame_current))


DOWN_TAG_MAX_REPROJECTION_PX = 1.5


@dataclass(frozen=True)
class TagSample:
    camera: str
    family: str
    tag_id: int
    exposure_us: int
    received_mono_s: float
    identity: tuple
    hamming: int
    margin: float
    minimum_corner_border_px: float
    reprojection_px: float
    center_error_m: float
    horizontal_speed_m_s: float
    vertical_speed_m_s: float


class TerminalGate:
    """Revoke descent as soon as there is no qualifying live observation."""
    def __init__(self, identity):
        if not identity:
            raise ValueError("terminal reference must be locked")
        self.identity = identity
        self.started = self.last = None
        self.count = 0

    def update(self, tag, *, now_us, now_mono_s, position_offboard):
        good = (tag is not None and position_offboard is True
                and (tag.camera,tag.family,tag.tag_id)==("down","tag36h11",0)
                and tag.identity==self.identity and tag.hamming==0
                and math.isfinite(tag.margin) and tag.margin>=35
                and math.isfinite(tag.minimum_corner_border_px) and tag.minimum_corner_border_px>=20
                and type(tag.exposure_us) is int and tag.exposure_us>0
                and 0<= now_us-tag.exposure_us <=200_000 and 0<=now_mono_s-tag.received_mono_s<=.23
                and 0<=tag.reprojection_px<=DOWN_TAG_MAX_REPROJECTION_PX and 0<=tag.center_error_m<=.079
                and 0<=tag.horizontal_speed_m_s<=.15 and abs(tag.vertical_speed_m_s)<=.17)
        if not good or (self.last is not None and tag.exposure_us<self.last):
            self.started,self.last,self.count=None,None,0
            return False
        if self.last is None or tag.exposure_us-self.last>200_000:
            self.started,self.last,self.count = tag.exposure_us,None,0
        if tag.exposure_us != self.last:
            self.last=tag.exposure_us
            self.count += 1
        return self.count>=5 and self.last-self.started>=550_000
