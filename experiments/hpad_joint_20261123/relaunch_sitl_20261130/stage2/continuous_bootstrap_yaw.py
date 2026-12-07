"""Bounded heading sweep inside the original low H-pad attitude bootstrap."""
import math

# A C2 profile, started only after the existing lateral shift and altitude
# checks.  No change to roll, pitch, thrust, pressure or position demands.
KNOTS = ((0., 0.), (3., 13.), (8.5, -13.), (11.5, 0.))
DURATION_S=KNOTS[-1][0]
HEADING_SETTLED_RAD=math.radians(3.)
CENTER_Z_M=(2.170,2.60)
MIN_START_Z_M=2.197


def sweep_angle(elapsed_s):
    if not math.isfinite(elapsed_s) or elapsed_s<=0. or elapsed_s>=DURATION_S:
        return 0.
    for (a,x),(b,y) in zip(KNOTS,KNOTS[1:]):
        if elapsed_s<=b:
            u=(elapsed_s-a)/(b-a)
            return math.radians(x+(y-x)*u**3*(10.+u*(-15.+6.*u)))
    return 0.


def heading_ready(elapsed_s, actual, origin):
    return elapsed_s>=DURATION_S and abs(math.remainder(actual-origin,math.tau))<=HEADING_SETTLED_RAD
