"""Brake relative to the floor and recenter within the surveyed turn volume."""

from collections import deque
from dataclasses import dataclass
import math

LEGACY_DRIFT_M = .205
MAX_HEIGHT_M = .18
MAX_RECOVERY_S = 12.
START_DRIFT_M = .085
PREDICT_DRIFT_M = .055
OUTWARD_SPEED_M_S = .070
LOCK_STEP_M = .048
RECENTER_STEP_M = .055
RESUME_RADIUS_M = .05
RESUME_DWELL_US = 450_000
CAMERA_GAP_US = 240_000

# Budget for local/world registration, motion during sensing and command
# response, and stopping. Deceleration is a design assumption, not a flight
# measurement; the extra fixed braking reserve applies even at zero speed.
REGISTRATION_RESERVE_M = (.10, .10, .075)
BASE_STOP_RESERVE_M = (.05, .05, .035)
BRAKING_DECEL_M_S2 = .16
RESPONSE_S = .35
UNKNOWN_SPEED_M_S = .075
MAX_FEEDFORWARD_M_S = .18
CAMERA_BRAKE_GAIN = 1.15
LOCK_FLOW_BLEND = .75
MAX_LOCK_FEEDFORWARD_M_S = .13
FLOOR_VELOCITY_DISAGREEMENT_M_S = .08
FLOOR_DISAGREEMENT_DRIFT_M = .025


@dataclass(frozen=True)
class TurnObservation:
    exposure_us: int
    offset_ne: tuple
    up: float


@dataclass(frozen=True)
class TurnSpace:
    origin_enu: tuple
    yaw_delta: float
    low_enu: tuple
    high_enu: tuple

    def enu(self,north,east,down):
        c,s = math.cos(self.yaw_delta),math.sin(self.yaw_delta)
        return c*east-s*north,s*east+c*north,-down

    def braking_room(self, *, sim, observation, camera_velocity, local_velocity):
        if observation is None:
            point,age = self.origin_enu,0.
        else:
            offset = self.enu(*observation.offset_ne,-observation.up)
            point = tuple(a+b for a,b in zip(self.origin_enu,offset,strict=True))
            age = max(0.,sim-observation.exposure_us/1e6)
        px4 = self.enu(*local_velocity)
        camera = self.enu(*camera_velocity) if camera_velocity is not None else None
        # A camera and a PX4 disagreement cannot increase the available room:
        # take the greater predicted motion toward each individual face.
        room = []
        for i,(x,lo,hi) in enumerate(zip(point,self.low_enu,self.high_enu,strict=True)):
            for sign,distance in ((-1,x-lo),(1,hi-x)):
                observed = sign*camera[i] if camera is not None else UNKNOWN_SPEED_M_S
                speed = max(0.,sign*px4[i],observed)
                travel = speed*(age+RESPONSE_S)+speed*speed/(2*BRAKING_DECEL_M_S2)
                room.append(distance-REGISTRATION_RESERVE_M[i]-BASE_STOP_RESERVE_M[i]-travel)
        return min(room)


@dataclass(frozen=True)
class TurnDecision:
    action: str
    reason: str = ""
    target_ned: tuple | None = None
    yaw: float | None = None
    entered: bool = False
    camera_speed_m_s: float | None = None
    outward_speed_m_s: float | None = None
    camera_velocity_ned: tuple | None = None
    velocity_feedforward_ned: tuple | None = None
    braking_room_m: float | None = None
    yaw_rate_scale: float = 0.


class TurnRecovery:
    """Prioritize braking and recentering with Offboard authority unchanged."""

    def __init__(self, space=None):
        self.space = space
        self.samples = deque(maxlen=24)
        self.latest = self.last_flow = None
        self.started = self.yaw = self.brake_since = self.brake_target = None
        self.gap_target = None
        self.clear_calm()

    def clear_calm(self):
        self.calm_first = None
        self.calm_count = 0

    def track_flow(self, observation):
        previous = self.samples[-1] if self.samples else None
        stamp = observation.exposure_us
        if previous and stamp < previous.exposure_us:
            self.clear_calm()
            return False,None,None,None
        if previous and stamp-previous.exposure_us > CAMERA_GAP_US:
            self.samples.clear()
            self.clear_calm()
            previous = None
        fresh = previous is None or stamp > previous.exposure_us
        if fresh:
            self.samples.append(observation)
        for first in reversed(self.samples):
            delta = stamp-first.exposure_us
            if 160_000 <= delta <= 360_000:
                flow = tuple((a-b)*1e6/delta for a,b in zip(observation.offset_ne,first.offset_ne,strict=True))
                radius = math.hypot(*observation.offset_ne)
                outward = sum(a*b for a,b in zip(flow,observation.offset_ne,strict=True))/radius if radius else 0.
                return fresh,math.hypot(*flow),outward,(*flow,-(observation.up-first.up)*1e6/delta)
        return fresh,None,None,None

    @staticmethod
    def feedforward(velocity, flow, *, blend=1., limit=MAX_FEEDFORWARD_M_S):
        # Blend out the local velocity error in favor of opposing actual
        # floor-relative motion. Keep a softer correction while yawing.
        n,e = (blend*(p-CAMERA_BRAKE_GAIN*q) for p,q in zip(velocity[:2],flow[:2],strict=True))
        scale = min(1.,limit/max(math.hypot(n,e),1e-9))
        return (n*scale,e*scale,0.)

    def step(self, *, sim, actual, heading, velocity, observation, angular_ok):
        if self.started is not None and sim-self.started > MAX_RECOVERY_S:
            return TurnDecision("STOP","airborne_turn_recovery_timeout")

        new,speed,outward,flow = False,None,None,None
        if observation is not None:
            new,speed,outward,flow = self.track_flow(observation)
            if self.latest is None or observation.exposure_us>=self.latest.exposure_us:
                self.latest,self.last_flow = observation,flow
        room = (self.space.braking_room(sim=sim,observation=self.latest,camera_velocity=self.last_flow,
                                        local_velocity=velocity) if self.space else None)
        if room is not None and room < 0.:
            return TurnDecision("STOP","airborne_turn_insufficient_braking_room",braking_room_m=room)

        if observation is None:
            self.clear_calm()
            if self.started is None:
                return TurnDecision("TRACK",braking_room_m=room)
            if self.gap_target is None:
                self.gap_target = tuple(actual)
            # No stale feedforward. A short publication gap need not restart
            # the whole braking dwell when fresh same-reference flow returns.
            return TurnDecision("HOLD","turn_recovery_waiting_for_camera",self.gap_target,self.yaw,
                                braking_room_m=room)
        self.gap_target = None
        drift = math.hypot(*observation.offset_ne)
        if abs(observation.up)>MAX_HEIGHT_M or (self.space is None and drift>LEGACY_DRIFT_M):
            return TurnDecision("STOP","airborne_turn_outside_drift_envelope",braking_room_m=room)

        # Floor flow has already been estimated across distinct exposures.
        # Stop adding yaw before cancelling a biased local velocity consumes
        # the available feedforward. Keep the same brake and clearance limits.
        conflicting_motion = (flow is not None and outward is not None
            and outward > .025 and drift >= FLOOR_DISAGREEMENT_DRIFT_M
            and sum(a*b for a,b in zip(velocity[:2], observation.offset_ne, strict=True)) < -.025*drift
            and math.dist(velocity[:2], flow[:2]) >= FLOOR_VELOCITY_DISAGREEMENT_M_S)
        entered = self.started is None and (
            conflicting_motion or
            drift >= START_DRIFT_M or
            (drift >= PREDICT_DRIFT_M and outward is not None and outward >= OUTWARD_SPEED_M_S) or
            (room is not None and room < .065 and drift >= PREDICT_DRIFT_M
             and outward is not None and outward > .025)
        )
        if entered:
            self.started,self.yaw = sim,heading
            self.brake_since,self.brake_target = sim,tuple(actual)

        def result(action, reason="", target=None, feedforward=None, yaw_scale=0.):
            return TurnDecision(action,reason,target,self.yaw,entered,speed,outward,flow,feedforward,room,yaw_scale)

        if self.started is None:
            n,e = observation.offset_ne
            scale = min(.8,LOCK_STEP_M/max(drift,1e-9))
            goal = (actual[0]-n*scale,actual[1]-e*scale,actual[2])
            ff = (self.feedforward(velocity,flow,blend=LOCK_FLOW_BLEND,limit=MAX_LOCK_FEEDFORWARD_M_S)
                  if flow is not None else None)
            yaw_scale = max(.25,min(1.,(START_DRIFT_M-drift)/.045))
            if outward is not None and outward > .035 and drift > .025:
                yaw_scale *= .65
            # Do not add yaw until the floor reference produces a velocity.
            return result("TRACK","turn_floor_lock",goal,ff,yaw_scale if flow is not None else 0.)

        moving = math.hypot(*velocity)
        if flow is None:
            if self.brake_since is None:
                self.brake_since,self.brake_target = sim,tuple(actual)
            return result("BRAKE","turn_recovery_requalifying_velocity",self.brake_target)

        ff = self.feedforward(velocity,flow)
        if self.brake_since is not None:
            if speed > .11 or moving > .13 or sim-self.brake_since < .22:
                # Remove any horizontal position term that could oppose the
                # camera brake while retaining the vertical hold.
                brake = (*actual[:2],self.brake_target[2]) if self.space else self.brake_target
                return result("BRAKE","turn_recovery_braking",brake,ff)
            self.brake_since = self.brake_target = None

        quiet = (drift <= RESUME_RADIUS_M and abs(observation.up) <= .065 and angular_ok
                 and speed <= .055 and moving <= .070)
        if not quiet:
            self.clear_calm()
        elif new:
            if self.calm_first is None:
                self.calm_first = observation.exposure_us
            self.calm_count += 1
            if self.calm_count >= 5 and observation.exposure_us-self.calm_first >= RESUME_DWELL_US:
                decision = result("RESUME","turn_recovery_settled",tuple(actual))
                self.__init__(self.space)
                return decision

        # Preserve the existing bounded position increment; camera velocity
        # adds physical damping even if the fused velocity is biased.
        scale = min(.70,RECENTER_STEP_M/max(drift,1e-9))
        n,e = observation.offset_ne
        down_step = max(-.028,min(.028,.55*observation.up))
        goal = (actual[0]-n*scale,actual[1]-e*scale,actual[2]+down_step)
        return result("RECENTER","turn_recovery_centering",goal,ff)
