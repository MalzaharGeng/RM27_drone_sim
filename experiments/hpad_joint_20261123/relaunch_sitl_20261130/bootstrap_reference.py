"""Align pre-inertial camera poses with a qualified H-pad AprilTag observation."""
from dataclasses import dataclass
import math

import numpy as np

# Harrier front-left camera calibration from the frozen model. Runtime
# adapters must select a matching camera/IMU calibration profile.
LEFT_OPTICAL_TO_FLU = np.array(((0., 0., 1.), (-1., 0., 0.), (0., -1., 0.)))
LEFT_IN_BODY_FLU = np.array((.0485, .025, -.0057))


def rotation(quat_wxyz):
    q = np.asarray(quat_wxyz, dtype=float)
    if q.shape != (4,) or not np.isfinite(q).all() or not .98 <= np.linalg.norm(q) <= 1.02:
        raise ValueError("invalid pose quaternion")
    w, x, y, z = q / np.linalg.norm(q)
    return np.array(((1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)),
                     (2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)),
                     (2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y))))


def yaw_matrix(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array(((c, -s, 0.), (s, c, 0.), (0., 0., 1.)))


def pose_vector(values):
    v = np.asarray(values, dtype=float)
    if v.shape != (3,) or not np.isfinite(v).all():
        raise ValueError("invalid 3D position")
    return v


@dataclass(frozen=True)
class StereoPose:
    sample_us: int
    camera_xyz: tuple
    camera_wxyz: tuple


@dataclass(frozen=True)
class Survey:
    sample_us: int
    body_enu: tuple
    body_yaw_enu: float


class HpadAlignment:
    """A single rigid transform; do not silently recenter after a map reset."""

    def __init__(self, stereo, survey, *, level_roll_pitch, tolerance_us=60_000):
        if (not 0 < stereo.sample_us or not 0 < survey.sample_us
                or abs(stereo.sample_us-survey.sample_us) > tolerance_us
                or not math.isfinite(survey.body_yaw_enu)
                or not all(math.isfinite(a) and abs(a) <= math.radians(8)
                           for a in level_roll_pitch) or len(level_roll_pitch) != 2):
            raise ValueError("fresh, synchronized and level H-pad pose required")
        # Survey yaw and independent PX4 roll/pitch share the physical body.
        r, p = level_roll_pitch
        cr, sr, cp, sp = math.cos(r), math.sin(r), math.cos(p), math.sin(p)
        body_to_enu = yaw_matrix(survey.body_yaw_enu) @ np.array((
            (cp, sp*sr, sp*cr), (0., cr, -sr), (-sp, cp*sr, cp*cr)))
        camera_to_slam = rotation(stereo.camera_wxyz)
        self.to_enu = body_to_enu @ LEFT_OPTICAL_TO_FLU @ camera_to_slam.T
        self.origin_enu = (pose_vector(survey.body_enu) + body_to_enu @ LEFT_IN_BODY_FLU
                           - self.to_enu @ pose_vector(stereo.camera_xyz))
        self.first_us = stereo.sample_us

    def body_in_enu(self, stereo):
        if stereo.sample_us < self.first_us:
            raise ValueError("stereo sample preceding the anchor")
        body = self.to_enu @ rotation(stereo.camera_wxyz) @ LEFT_OPTICAL_TO_FLU.T
        return tuple(self.origin_enu + self.to_enu @ pose_vector(stereo.camera_xyz)
                     - body @ LEFT_IN_BODY_FLU)
