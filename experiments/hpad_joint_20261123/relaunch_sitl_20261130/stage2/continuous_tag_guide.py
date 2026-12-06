"""Bounded approach correction from consecutive distinct stereo Tag frames."""
from collections import deque
import math
import statistics

REAR_IDENTITY = "hpad_rear_id1"
FRONT_MAX_AGE_US = 240_000
STATIONARY_WAIT_S = 8.
STATIONARY_MAX_OFFSET_M = .52
STATIONARY_MAX_SPEED_M_S = .10
# Rate of the coordinate adjustment only; the PX4 hover target stays fixed.
STATIONARY_RATE_M_S = .32
STATIONARY_TOLERANCE_M = .025


def limit(vector, radius):
    m = math.hypot(*vector)
    return tuple(x*radius/m for x in vector) if m > radius else tuple(vector)


class FrontGuide:
    def __init__(self):
        self.samples = deque(maxlen=6)
        self.offset = (0., 0.)
        self.engaged = False
        self.last_used_us = None
        self.registered = None
        self.stationary_samples = deque(maxlen=12)
        self.stationary_identity = None

    @staticmethod
    def residual(row, sim_us, local_enu, velocity_enu):
        if row is None or not 0<=sim_us-row["exposure_us"]<=FRONT_MAX_AGE_US:
            return None
        age = (sim_us-row["exposure_us"])*1e-6
        return tuple(x+age*v-p for x,v,p in zip(row["xyz"],velocity_enu,local_enu,strict=True))

    def stationary(self, row, *, sim_us, local_enu, velocity_enu, dt, agrees, envelope):
        """Re-register a bounded drift while the caller holds a fixed PX4 target."""
        window = self.stationary_samples
        delta = self.residual(row,sim_us,local_enu,velocity_enu)
        if delta is None:
            if window and sim_us-window[-1][0]>FRONT_MAX_AGE_US:
                window.clear()
            return None
        identity = (row["epoch"],tuple(row["origin"]))
        if self.stationary_identity is not None and identity!=self.stationary_identity:
            window.clear()
            return None
        if (not agrees or math.hypot(*velocity_enu)>STATIONARY_MAX_SPEED_M_S
                or math.hypot(*delta[:2])>STATIONARY_MAX_OFFSET_M or abs(delta[2])>.20
                or min(row["stereo_residual_px"])<0 or max(row["stereo_residual_px"])>.65 or row["margin"]<65
                or not envelope.contains(row["xyz"])):
            window.clear()
            return None
        self.stationary_identity = identity
        t = row["exposure_us"]
        if window and not 0<=t-window[-1][0]<=FRONT_MAX_AGE_US:
            window.clear()
        if not window or t>window[-1][0]:
            window.append((t,delta[:2],tuple(row["xyz"])))
        if len(window)<6 or t-window[0][0]<550_000:
            return None
        center = tuple(statistics.median(x[i] for _,x,_ in window) for i in range(2))
        anchor = tuple(statistics.median(x[i] for _,_,x in window) for i in range(3))
        if (max(math.dist(x,center) for _,x,_ in window)>.035
                or max(math.dist(x,anchor) for _,_,x in window)>.045):
            return None
        step = limit(tuple(x-y for x,y in zip(center,self.offset,strict=True)),STATIONARY_RATE_M_S*dt)
        self.offset = tuple(x+y for x,y in zip(self.offset,step,strict=True))
        corrected = (local_enu[0]+self.offset[0], local_enu[1]+self.offset[1], local_enu[2])
        if (math.dist(center,self.offset)>STATIONARY_TOLERANCE_M
                or not envelope.contains(corrected)):
            return None
        self.registered = center
        self.engaged = True
        self.last_used_us = t
        self.samples.clear()
        return t

    def step(self, row, *, sim_us, local_enu, velocity_enu, dt):
        """Return the latest correction and the exposure that actually guided it."""
        delta = self.residual(row,sim_us,local_enu,velocity_enu)
        if delta is None:
            self.samples.clear()
            return self.offset, None
        t = row["exposure_us"]
        if self.registered is None:
            position_ok = math.hypot(*delta[:2])<=.25 and abs(delta[2])<=.30
        else:
            position_ok = (abs(delta[2])<=.20 and math.dist(delta[:2],self.registered)<=.075
                           and (row["epoch"],tuple(row["origin"]))==self.stationary_identity)
        if not position_ok:
            self.samples.clear()
            return self.offset, None
        if self.samples and (t < self.samples[-1][0] or t-self.samples[-1][0] > 260_000):
            self.samples.clear()
        if not self.samples or t > self.samples[-1][0]:
            self.samples.append((t, delta[:2]))
        if len(self.samples) < 4 or t-self.samples[0][0] < 275_000:
            return self.offset, None
        reference = tuple(statistics.median(x[i] for _, x in self.samples) for i in range(2))
        if max(math.dist(x, reference) for _, x in self.samples) > .075:
            return self.offset, None
        if self.registered is None:
            desired = limit(reference, .18)
        else:
            refine = limit(tuple(x-y for x,y in zip(reference,self.registered,strict=True)),.025)
            desired = tuple(x+d for x,d in zip(self.registered,refine,strict=True))
        step = limit(tuple(x-y for x,y in zip(desired,self.offset)), .13*dt)
        self.offset = tuple(x+y for x,y in zip(self.offset,step))
        self.engaged = True
        self.last_used_us = t
        return self.offset, t


def touchdown_setpoint(body_xy, observed_body_xy, target_xy, max_step=.06):
    """Move the local XY setpoint by the surveyed body error, without a camera offset."""
    shift = limit(tuple(t-p for t,p in zip(target_xy, observed_body_xy, strict=True)), max_step)
    return tuple(p+d for p,d in zip(body_xy, shift, strict=True))
