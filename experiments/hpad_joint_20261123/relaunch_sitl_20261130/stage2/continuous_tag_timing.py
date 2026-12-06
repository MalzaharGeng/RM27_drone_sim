"""Pair terminal down-camera exposures with nearby PX4 attitude samples."""
from dataclasses import dataclass

import cv2
import numpy as np


WAIT_US = 75_000
NEAREST_US = 20_000
BRACKET_SIDE_US = 45_000
BRACKET_SPAN_US = 75_000


@dataclass(frozen=True)
class AttitudeMatch:
    exposure_wall_us: int | None
    sample: tuple | None
    method: str
    bracket_us: tuple[int, int] | None = None


def match_attitude(exposure_wall_us, samples, *, epoch, waited_us):
    """Return None while waiting; never extrapolate or cross an attitude reset."""
    expired = waited_us >= WAIT_US
    if exposure_wall_us is None:
        return AttitudeMatch(None,None,"missing_clock") if expired else None
    t = exposure_wall_us
    before = max((a for a in samples if a[0]<=t),key=lambda a:a[0],default=None)
    after = min((a for a in samples if a[0]>=t),key=lambda a:a[0],default=None)
    # Reject rather than borrowing a sample from a different reference.
    if epoch is None or any(a is not None and a[2]!=epoch for a in (before,after)):
        return AttitudeMatch(t,None,"wrong_epoch")
    if before and after:
        first,last = before[0],after[0]
        if first==last:
            return AttitudeMatch(t,before,"exact",(0,0))
        if t-first<=BRACKET_SIDE_US and last-t<=BRACKET_SIDE_US and last-first<=BRACKET_SPAN_US:
            relative = cv2.Rodrigues(before[1].T @ after[1])[0]
            if not np.linalg.norm(relative)<=np.deg2rad(8.):
                return AttitudeMatch(t,None,"attitude_discontinuity")
            rotation = before[1] @ cv2.Rodrigues(relative*((t-first)/(last-first)))[0]
            return AttitudeMatch(t,(t,rotation,epoch),"interpolated",(first-t,last-t))
    if not expired:
        return None
    best = min((a for a in (before,after) if a is not None),key=lambda a:abs(a[0]-t),default=None)
    if best is not None and abs(best[0]-t)<=NEAREST_US:
        return AttitudeMatch(t,best,"nearest",(best[0]-t,best[0]-t))
    return AttitudeMatch(t,None,"missing_attitude")
