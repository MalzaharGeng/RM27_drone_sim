"""Qualify a disarmed PX4 estimator reset against the original board VIO anchor."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class BoardAnchor:
    position: tuple
    heading: float
    pressure_pa: float
    epoch: tuple


def compatible_reset(old, new):
    # (xy, z, heading, vxy, vz), full VIO identity, VIO reset counter.
    if not new or not old or old==new or old[1:]!=new[1:]:
        return False
    a,b = old[0],new[0]
    return len(a)==len(b)==5 and a[0]==b[0] and a[2]==b[2]


def matches_anchor(anchor, *, local, vision, heading, pressure_pa, pressure_difference_m):
    if anchor is None or pressure_pa is None or pressure_difference_m is None:
        return False
    if not all(map(math.isfinite,(*local,*vision,heading,pressure_pa,pressure_difference_m))):
        return False
    return (math.dist(vision,anchor.position)<=.08 and math.dist(local,anchor.position)<=.08
            and math.dist(local,vision)<=.055
            and abs(math.remainder(heading-anchor.heading,math.tau))<=.08
            and abs(pressure_difference_m)<=.26)
