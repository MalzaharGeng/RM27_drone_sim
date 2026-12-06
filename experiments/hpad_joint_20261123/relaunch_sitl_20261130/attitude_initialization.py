"""Sensor-based bootstrap for attitude Offboard; no ROS, RC or truth input."""
from dataclasses import dataclass
import math

from pressure_height import pressure_height_m
from historical_motion import physical_motion


def clip(value, lo, hi):
    return min(hi, max(lo, value))


@dataclass(frozen=True)
class Observations:
    t: float
    pressure_pa: float
    pressure_age_s: float
    stereo_ne: tuple
    stereo_velocity_ne: tuple
    stereo_age_s: float
    attitude_age_s: float
    yaw_ned: float
    epoch: tuple
    airborne: bool
    authority_ok: bool
    clearance_ok: bool
    mature: bool = False
    ekf_healthy: bool = False
    aligned: bool = False
    local_ned: tuple | None = None
    local_yaw: float | None = None
    horizontal_reset: tuple = ()
    position_active: bool = False
    local_velocity_ned: tuple | None = None
    local_age_s: float = math.inf
    stop: bool = False
    vertical_acceleration_m_s2: float | None = None
    lateral_acceleration_m_s2: float | None = None
    forward_acceleration_m_s2: float | None = None


@dataclass(frozen=True)
class Attitude:
    roll: float
    pitch: float
    yaw: float
    thrust: float


@dataclass(frozen=True)
class Handoff:
    ned: tuple
    yaw: float


class Bootstrap:
    """Takes over only after current Offboard/ARM evidence, captured on the H pad."""

    def __init__(self, ground, *, reference_pressure_pa, hover_thrust,
                 max_height_m, radius_m, target_height_m=.80, deadline_s=45., forward_excitation_m=.10, measured_sitl_dynamics=False, excitation="baseline",
                 right_offset_m=.065):
        if not (self.valid(ground) and ground.airborne is False and
                .25 <= hover_thrust <= .75
                and ((.27 <= target_height_m <= .42) if excitation == "right_low" else (.60 <= target_height_m <= 1.2))
                and target_height_m+.15 < max_height_m <= 2. and .20 <= radius_m <= .70
                and 8 <= deadline_s <= 85 and 0 < forward_excitation_m <= .18):
            raise ValueError("bootstrap requires confirmed ground and a measured operating envelope")
        if abs(pressure_height_m(ground.pressure_pa,reference_pressure_pa)) > .20:
            raise ValueError("barometer has moved from its stationary H-pad reference")
        self.p0, self.hover = reference_pressure_pa, hover_thrust
        self.limit_h, self.limit_r, self.nominal, self.deadline = max_height_m,radius_m,target_height_m,deadline_s
        self.forward_excitation = forward_excitation_m
        self.measured_sitl_dynamics = measured_sitl_dynamics
        if (excitation not in ("baseline","historic","right","right_low")
                or (excitation!="baseline" and not measured_sitl_dynamics)
                or not .045<=right_offset_m<=.075):
            raise ValueError("unknown excitation profile")
        self.excitation=excitation
        self.low=excitation=="right_low"
        self.offset_enabled=excitation in ("right","right_low")
        self.right_offset=right_offset_m
        self.shift_at=None
        self.right_target=0.
        self.t0 = self.last = ground.t
        self.epoch, self.anchor, self.yaw = ground.epoch, tuple(ground.stereo_ne), ground.yaw_ned
        self.filtered = self.velocity = self.pressure_velocity = self.integral = 0.
        self.air_since = self.excite_at = self.ready_since = self.first_position_at = None
        self.handoff = self.reset = self.candidate_epoch = None
        self.target = (target_height_m, 0.)
        self.phase, self.reason = "CLIMB", ""

    @staticmethod
    def valid(f):
        return (bool(f.epoch) and type(f.airborne) is bool and f.authority_ok is True and f.clearance_ok is True
                and len(f.stereo_ne) == len(f.stereo_velocity_ne) == 2
                and all(math.isfinite(x) for x in
                        (f.t,f.pressure_pa,*f.stereo_ne,*f.stereo_velocity_ne,f.yaw_ned))
                and all(0 <= x <= .20 for x in (f.stereo_age_s,f.pressure_age_s,f.attitude_age_s)))

    def fail(self, reason):
        self.phase,self.reason = "WITHDRAW",reason
        return None

    def update(self, f):
        if self.phase == "WITHDRAW":
            return None
        if f.stop:
            return self.fail("human_stop")
        if not self.valid(f) or f.epoch != self.epoch or not 0 < f.t-self.last <= .20:
            return self.fail("bootstrap_observation_or_authority_invalid")
        dt = f.t-self.last
        self.last = f.t
        if f.t-self.t0 > self.deadline:
            return self.fail("bootstrap_timeout")
        try:
            h = pressure_height_m(f.pressure_pa,self.p0)
        except ValueError:
            return self.fail("pressure_invalid")
        old = self.filtered
        self.filtered += dt/(.28+dt)*(h-self.filtered)
        self.pressure_velocity += dt/(.35+dt)*((self.filtered-old)/dt-self.pressure_velocity)
        if self.measured_sitl_dynamics:
            # Raw barometer remains the only height observation; raw IMU adds
            # high-frequency damping. Pressure velocity removes inertial drift.
            acc=f.vertical_acceleration_m_s2
            if acc is None or not math.isfinite(acc) or abs(acc)>6.0:
                return self.fail("raw_vertical_acceleration_invalid")
            predicted=self.velocity+dt*acc
            correction_tau=1.55 if self.low else .55
            self.velocity=predicted+dt/(correction_tau+dt)*(self.pressure_velocity-predicted)
        else:
            self.velocity=self.pressure_velocity
        if (math.dist(f.stereo_ne,self.anchor)>self.limit_r or
                not -.30 <= self.filtered <= self.limit_h or
                abs(math.remainder(f.yaw_ned-self.yaw,math.tau)) > math.radians(25)):
            return self.fail("left_initialization_envelope")
        if self.air_since is not None and f.airborne is not True:
            return self.fail("lost_confirmed_airborne")
        if self.air_since is None and f.airborne is True:
            self.air_since = f.t

        eligible = (f.airborne is True and f.mature is True and f.ekf_healthy is True and f.aligned is True
                    and bool(f.horizontal_reset) and f.local_ned is not None and len(f.local_ned)==3
                    and f.local_velocity_ned is not None and len(f.local_velocity_ned)==3
                    and math.hypot(*f.local_velocity_ned)<=.20 and 0 <= f.local_age_s <= .20
                    and all(math.isfinite(x) for x in (*f.local_ned,*f.local_velocity_ned,
                                                      f.local_yaw if f.local_yaw is not None else math.nan))
                    and (.18 if self.low else .35) <= self.filtered <= self.limit_h and abs(self.velocity)<=.23
                    and math.hypot(*f.stereo_velocity_ne)<=.22)
        if not eligible or (self.candidate_epoch is not None and self.candidate_epoch != f.horizontal_reset):
            self.ready_since = None
        self.candidate_epoch = f.horizontal_reset if eligible else None
        if self.handoff is not None:
            if not eligible or f.horizontal_reset != self.reset:
                return self.fail("position_handoff_feedback_lost")
            if f.position_active is True:
                self.phase = "POSITION"
            elif f.t-self.first_position_at > 1.:
                return self.fail("position_handoff_unconfirmed")
            return self.handoff

        desired = min(self.nominal, (.22 if self.low else .33)*(f.t-self.t0))
        x = 0.
        feedforward = along_velocity = pitch_pulse = right_velocity = 0.
        right=0.
        c,s = math.cos(self.yaw),math.sin(self.yaw)
        rn,re = -s,c
        right_measured=rn*(f.stereo_ne[0]-self.anchor[0])+re*(f.stereo_ne[1]-self.anchor[1])
        right_rate=rn*f.stereo_velocity_ne[0]+re*f.stereo_velocity_ne[1]
        if self.offset_enabled:
            if f.airborne and self.filtered>=(.16 if self.low else .35) and f.t-self.air_since>=.6 and self.shift_at is None:
                self.shift_at=f.t
            if self.shift_at is not None:
                duration=1.40 if self.low else 1.25
                u=clip((f.t-self.shift_at)/duration,0.,1.)
                right=self.right_offset*u**3*(10+u*(-15+6*u))
                right_velocity=self.right_offset*(30*u*u*(1-u)**2)/duration*(.48 if self.low else 1.)
                if f.mature is not True and self.excite_at is None:
                    self.phase="SHIFT_RIGHT"
                if self.excite_at is None and f.mature is not True and f.t-self.shift_at>4.0:
                    return self.fail("right_shift_not_confirmed")
        self.right_target=right
        if f.airborne and self.filtered >= (.23 if self.low else .60) and f.t-self.air_since>=.6 and self.excite_at is None:
            if (not self.offset_enabled or (self.shift_at is not None
                    and right_measured>=self.right_offset-.024
                    and abs(right_rate)<=.13)):
                self.excite_at = f.t
        if self.measured_sitl_dynamics and f.airborne:
            # The surveyed corridor is tighter forward of the pad. Move the
            # excitation midpoint 25 mm aft without changing the H-pad origin.
            x = (-.021*clip((self.filtered-.14)/.10,0.,1.) if self.low
                 else -.025*clip((self.filtered-.32)/.28,0.,1.))
        if self.excite_at is not None and f.mature is not True:
            # Finite, smooth bounded motion along the original heading.
            elapsed = f.t-self.excite_at
            ramp = clip(elapsed/1.4,0.,1.)
            ramp = ramp*ramp*(3-2*ramp)
            if self.excitation=="historic":
                cy,sy=math.cos(self.yaw),math.sin(self.yaw)
                offset=cy*(f.stereo_ne[0]-self.anchor[0])+sy*(f.stereo_ne[1]-self.anchor[1])
                velocity=cy*f.stereo_velocity_ne[0]+sy*f.stereo_velocity_ne[1]
                heave,vz,az,dx,along_velocity,pitch_pulse=physical_motion(
                    elapsed,offset,velocity,amplitude=min(.050,1.25*self.forward_excitation))
                desired=self.nominal+heave
                x+=dx
                feedforward=az/21.55+.13*vz
            elif self.measured_sitl_dynamics:
                # Harrier hover: 773 rad/s, ESC span 850 rad/s. Around hover
                # d(az)/d(thrust) is 21.55 m/s^2 per normalized command.
                # Slow displacement accumulates keyframe motion. The short,
                # smoothly introduced acceleration component supplies frame-to-
                # frame IMU change with sub-centimetre displacement.
                w = math.tau/(2.4 if self.low else 3.6)
                vertical = (.046 if self.low else .08)*ramp*math.sin(w*elapsed)
                onset,rise=(.22,.80) if self.offset_enabled else (1.1,1.)
                burst = clip((elapsed-onset)/rise,0.,1.)
                burst = burst*burst*(3-2*burst)
                acceleration = -w*w*vertical + (1.46 if self.low else 1.36)*burst*math.sin(math.tau*2.7*elapsed)
                if self.low and self.filtered<.18:
                    acceleration*=clip((self.filtered-.11)/.07,0.,1.)
                desired = self.nominal + vertical
                feedforward = acceleration/21.55
            else:
                desired = self.nominal + .13*ramp*math.sin(math.tau*elapsed/2.8)
            fore_start=1.4 if self.low else (2.4 if self.offset_enabled else 4.)
            if elapsed>=fore_start and self.excitation!="historic":
                age=elapsed-fore_start
                factor=clip(age/.60,0.,1.) if self.offset_enabled else 1.
                if self.low:
                    wxy=math.tau/2.65
                    along_velocity=.70*factor*self.forward_excitation*wxy*math.cos(wxy*age)
                    x+=factor*self.forward_excitation*math.sin(wxy*age)
                else:
                    x += factor*(self.forward_excitation*math.sin(math.tau*age/3.1)
                     if self.measured_sitl_dynamics else self.forward_excitation*math.sin(math.pi*age/3.6)**4)
            self.phase = "EXCITE"
        elif f.mature is True:
            self.phase = "SETTLE"
            if eligible:
                self.ready_since = f.t if self.ready_since is None else self.ready_since
                if f.t-self.ready_since >= 1.5:
                    self.handoff = Handoff(tuple(f.local_ned),float(f.local_yaw))
                    self.reset = f.horizontal_reset
                    self.first_position_at = f.t
                    self.phase = "POSITION_REQUEST"
                    return self.handoff

        self.target = (desired, x)
        n,e = self.anchor[0]+c*x+rn*right,self.anchor[1]+s*x+re*right
        hp,hd=(3.1,2.65) if self.measured_sitl_dynamics else (2.0,1.4)
        an = hp*(n-f.stereo_ne[0])+hd*(c*along_velocity+rn*right_velocity-f.stereo_velocity_ne[0])+c*pitch_pulse
        ae = hp*(e-f.stereo_ne[1])+hd*(s*along_velocity+re*right_velocity-f.stereo_velocity_ne[1])+s*pitch_pulse
        if self.low:
            # Delay compensation uses the measured roll acceleration and
            # recent stereo velocity. Brake before reaching the surveyed edge.
            ar,af=f.lateral_acceleration_m_s2,f.forward_acceleration_m_s2
            if ar is None or af is None or not all(map(math.isfinite,(ar,af))):
                return self.fail("lateral_damping_unavailable")
            anticipated=right_rate+.16*clip(ar,-2.5,2.5)
            predicted=right_measured+.19*anticipated
            correction=2.35*(right-predicted)+1.65*(right_velocity-anticipated)
            if predicted>.106 and anticipated>0.:
                correction=min(correction,-.32-2.*anticipated)
            if predicted<-.042 and anticipated<0.:
                correction=max(correction,.32-2.*anticipated)
            correction=clip(correction,-.72,.72)
            residual=correction-(rn*an+re*ae)
            an+=rn*residual
            ae+=re*residual
            forward_measured=c*(f.stereo_ne[0]-self.anchor[0])+s*(f.stereo_ne[1]-self.anchor[1])
            forward_rate=c*f.stereo_velocity_ne[0]+s*f.stereo_velocity_ne[1]
            anticipated=forward_rate+.16*clip(af,-2.5,2.5)
            predicted=forward_measured+.19*anticipated
            correction=2.7*(x-predicted)+1.85*(along_velocity-anticipated)
            if predicted>.055 and anticipated>0.:
                correction=min(correction,-.34-2.*anticipated)
            if predicted<-.075 and anticipated<0.:
                correction=max(correction,.34-2.*anticipated)
            residual=clip(correction,-.85,.85)-(c*an+s*ae)
            an+=c*residual
            ae+=s*residual
        cy,sy = math.cos(f.yaw_ned),math.sin(f.yaw_ned)
        roll = clip((ae*cy-an*sy)/9.80665,-.13,.13)
        pitch = clip(-(an*cy+ae*sy)/9.80665,-.13,.13)
        # Predict through the measured filter lag for damping. Height remains
        # anchored to raw pressure, and the protection still checks its filter.
        predicted_height=self.filtered+.32*self.velocity if self.low else self.filtered
        error = desired-predicted_height
        self.integral = clip(self.integral+error*dt,-.65,.65)
        if self.low:
            kp,kd,ki=.070,.183,.024
            # The low-altitude log shows positive thrust bias on the fast
            # component because ESC speed maps to thrust quadratically.
            # Convert commanded acceleration through the measured motor curve.
            if feedforward:
                acceleration=feedforward*21.55
                feedforward=(772.89/850.)*(math.sqrt(1.+acceleration/9.8)-1.)
            high=clip((predicted_height-(self.nominal+.048))/.066,0.,1.)
            if high>0:
                feedforward-=high*max(feedforward,0.)
                error=min(error,self.nominal-predicted_height)
            if f.airborne and self.excite_at is not None:
                low=clip(((self.nominal-.076)-predicted_height)/.072,0.,1.)
                if low>0:
                    feedforward-=low*min(feedforward,0.)
                    error=max(error,self.nominal-predicted_height)
        else:
            kp,kd,ki=(.105,.13,.021) if self.measured_sitl_dynamics else (.11,.14,.035)
        thrust = (self.hover+kp*error-kd*self.velocity+ki*self.integral+feedforward)/(math.cos(roll)*math.cos(pitch))
        return Attitude(roll,pitch,self.yaw,clip(thrust,max(.12,self.hover-.18),min(.85,self.hover+.18)))
