"""Fail-closed prerequisites for a new SITL sortie; does not publish commands."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Ground:
    landed: bool
    contact: bool
    disarmed: bool
    released: bool
    tilt_deg: float
    angle_rate_deg_s: float
    motor_stopped: bool
    status_age_s: float
    attitude_age_s: float


def ground_action(g, *, flip_entry_deg=75.0):
    if not (15 < flip_entry_deg <= 180):
        return "UNCONFIRMED"
    if not (g.landed is True and g.contact is True and g.disarmed is True and g.released is True
            and g.motor_stopped is True and 0 <= g.status_age_s <= 1.6 and 0 <= g.attitude_age_s <= .20):
        return "UNCONFIRMED"
    if not (0 <= g.tilt_deg <= 180 and 0 <= g.angle_rate_deg_s <= 10):
        return "UNCONFIRMED"
    if g.tilt_deg <= 15:
        return "SKIP_FLIP"
    if g.tilt_deg >= flip_entry_deg:
        return "FLIP_REQUIRED"
    return "INHIBIT_INTERMEDIATE_TILT"


@dataclass(frozen=True)
class Recovery:
    ground: Ground
    flip_was_required: bool
    flip_reported_success: bool
    map_loaded_and_relocalized: bool
    hpad_transform_verified: bool
    expected_epoch: tuple
    actual_epoch: tuple
    pose_sample_us: int
    recovery_start_us: int
    pose_age_s: float
    fused_pos_vel_hgt: bool
    finite_valid_position_velocity: bool
    fault_clear: bool
    new_authority_observed: bool
    independent_height_valid: bool
    ascent_volume_verified: bool


def readiness(r):
    if ground_action(r.ground) != "SKIP_FLIP":
        return "ground_not_upright_and_still"
    if type(r.flip_was_required) is not bool or (r.flip_was_required and r.flip_reported_success is not True):
        return "flip_success_not_confirmed"
    if r.map_loaded_and_relocalized is not True or r.hpad_transform_verified is not True:
        return "map_or_hpad_reference_not_verified"
    if (not r.expected_epoch or r.actual_epoch != r.expected_epoch
            or type(r.pose_sample_us) is not int or type(r.recovery_start_us) is not int
            or not 0 < r.recovery_start_us < r.pose_sample_us
            or not 0 <= r.pose_age_s <= .2):
        return "stale_or_changed_reference"
    if not (r.fused_pos_vel_hgt is True and r.finite_valid_position_velocity is True and r.fault_clear is True):
        return "navigation_unhealthy"
    if r.new_authority_observed is not True:
        return "fresh_authority_missing"
    if r.independent_height_valid is not True or r.ascent_volume_verified is not True:
        return "takeoff_height_or_clearance_missing"
    return ""


def lift_confirmed(ground_down, down, *, landed, vertical_speed_m_s, cap_s, elapsed_s):
    """Require positive fresh climb evidence before enabling a heading phase."""
    return (all(map(math.isfinite, (ground_down, down, vertical_speed_m_s, cap_s, elapsed_s)))
            and 0 <= elapsed_s <= cap_s and landed is False and .9 <= ground_down-down <= 1.85
            and abs(vertical_speed_m_s) <= .15)
