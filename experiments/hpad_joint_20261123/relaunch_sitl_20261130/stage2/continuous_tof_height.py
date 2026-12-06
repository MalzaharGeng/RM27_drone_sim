"""Surface-relative range aiding for the opt-in RM27 SITL flight."""

from collections import deque
from dataclasses import dataclass
import math
import statistics

# Match the simulation sensor pose (FLU: x=.09, z=-.009).
SITL_OFFSET_FRD = (.09, 0., .009)
MAX_AGE_US = 120_000
MAX_ATTITUDE_DELTA_US = 55_000
SITL_PAD_CONTACT_M = .03615
MAX_CORRECTION_M = .025
BLIND_MARGIN_M = .010


def rotate(q, v):
    w,x,y,z = q
    a,b,c = v
    i,j,k = 2*(y*c-z*b),2*(z*a-x*c),2*(x*b-y*a)
    return a+w*i+y*k-z*j,b+w*j+z*i-x*k,c+w*k+x*j-y*i


@dataclass(frozen=True)
class Ray:
    stamp: int
    hit_ned: tuple
    height_m: float
    min_range: float
    beam_down: float
    offset_down: float
    max_range: float
    sample_shift_m: float = 0.


def sim_time_at_wall(clocks, wall_us):
    """Interpolate a PX4 sample onto Gazebo's clock, never using wall dt as sim dt."""
    lower=upper=None
    for sim,wall in reversed(clocks):
        if wall==wall_us:
            return sim
        if wall<wall_us:
            lower=sim,wall
            break
        upper=sim,wall
    if lower is None or upper is None:
        return None
    lo_sim,lo_wall=lower
    hi_sim,hi_wall=upper
    if not (0<hi_wall-lo_wall<=80_000 and 0<hi_sim-lo_sim<=16_000):
        return None
    return lo_sim+round((hi_sim-lo_sim)*(wall_us-lo_wall)/(hi_wall-lo_wall))


def project(*, stamp, now_us, attitude_sim_us, q, ned, distance, lower, upper):
    if not 0 <= now_us-stamp <= MAX_AGE_US or abs(stamp-attitude_sim_us)>MAX_ATTITUDE_DELTA_US:
        return None
    # ROS quaternion fields can be NumPy float32. Keep the geometry,
    # setpoints and audit records in native Python numeric types.
    q, ned = tuple(map(float,q)), tuple(map(float,ned))
    distance, lower, upper = map(float,(distance,lower,upper))
    norm = math.hypot(*q)
    if (not .98<=norm<=1.02 or not all(math.isfinite(x) for x in (*ned,distance,lower,upper))
            or stamp<=0 or attitude_sim_us<=0
            or not 0<lower<distance<upper):
        return None
    q=tuple(x/norm for x in q)
    offset=rotate(q,SITL_OFFSET_FRD)
    beam=rotate(q,(0.,0.,1.))
    if beam[2]<math.cos(math.radians(15.)):
        return None
    hit=tuple(a+b+distance*c for a,b,c in zip(ned,offset,beam,strict=True))
    return Ray(stamp,hit,offset[2]+distance*beam[2],lower,beam[2],offset[2],upper)


class SurfaceAnchor:
    """Freeze a stationary median from distinct, temporally adjacent samples."""
    def __init__(self):
        self.samples=deque(maxlen=24)
        self.value=None

    def collect(self, ray, *, visual_height, expected_contact):
        if self.value is not None:
            return self.value
        if ray is None or not math.isfinite(visual_height):
            self.samples.clear()
            return None
        estimated_contact=float(ray.height_m)-float(visual_height)
        if abs(estimated_contact-expected_contact)>.025:
            self.samples.clear()
            return None
        if self.samples:
            dt=ray.stamp-self.samples[-1][0]
            if dt<=0:
                return None
            if dt>120_000:
                self.samples.clear()
        self.samples.append((ray.stamp,estimated_contact))
        values=[v for _,v in self.samples]
        if len(values)>=5 and self.samples[-1][0]-self.samples[0][0]>=160_000 and max(values)-min(values)<=.022:
            self.value=statistics.median(values)
        return self.value


class HeightAid:
    """Apply one limited correction to PX4 fused height, without re-fusing VIO."""
    def __init__(self):
        self.bias=0.
        self.good_since=self.good_last=None
        self.ready=False

    def update(self, *, dt, anchor, ray, height, surface_ok):
        if anchor is None or ray is None or not surface_ok or not math.isfinite(height):
            return self.fallback(dt)
        height = float(height)
        # Compare projected and measured beam lengths at exposure. A farther
        # echo can be in range even when the expected surface is in the blind zone.
        expected=(height+anchor-ray.sample_shift_m-ray.offset_down)/ray.beam_down
        actual=(ray.height_m-ray.sample_shift_m-ray.offset_down)/ray.beam_down
        if not all(ray.min_range+BLIND_MARGIN_M < r < ray.max_range-.025 for r in (expected,actual)):
            return self.fallback(dt, "near_blind_or_out_of_range")
        measured=float(ray.height_m)-float(anchor)
        residual=measured-height
        if abs(residual)>.095:
            # A single ray cannot establish which surface produced the echo.
            # Reject its authority; existing PX4/VIO/Tag checks remain active.
            return self.fallback(dt, "disagrees", measured)
        if self.good_last is None or not 0<=ray.stamp-self.good_last<=MAX_AGE_US:
            self.good_since=ray.stamp
            self.ready=False
        self.good_last=ray.stamp
        if ray.stamp-self.good_since>=90_000:
            self.ready=True
        target=max(-MAX_CORRECTION_M,min(MAX_CORRECTION_M,.35*residual)) if self.ready else 0.
        self.slew(target,dt)
        return self.bias,("aided" if self.ready else "qualifying"),measured

    def slew(self,target,dt):
        limit=.12*max(0.,dt)
        self.bias += max(-limit,min(limit,target-self.bias))

    def fallback(self,dt,label="unavailable",measured=None):
        self.good_since=self.good_last=None
        self.ready=False
        self.slew(0.,dt)
        return self.bias,label,measured


def climb_setpoint(nominal_down, bias, *, ground_down, target_up):
    """Positive ToF residual means higher than estimated: aim lower (NED)."""
    return max(ground_down-target_up-MAX_CORRECTION_M,min(ground_down,nominal_down+bias))


def landing_step(fused_up, bias):
    # Smoothly reduce the existing approach step as the corrected height closes.
    return max(.025,min(.085,fused_up+bias-.045))
