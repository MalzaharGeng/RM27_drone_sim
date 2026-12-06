"""One immutable transform between the locked surveyed ENU frame and PX4 NED."""
from dataclasses import dataclass
import math


def rotate_en_to_ne(east, north, yaw_delta):
    c,s=math.cos(yaw_delta),math.sin(yaw_delta)
    return c*north-s*east,s*north+c*east


def finite_point(point):
    if len(point)!=3 or not all(math.isfinite(v) for v in point):
        raise ValueError("a finite three-dimensional point is required")
    return tuple(float(v) for v in point)


@dataclass(frozen=True)
class HpadFrame:
    enu_origin: tuple
    ned_origin: tuple
    yaw_delta: float
    epoch: tuple

    def __post_init__(self):
        object.__setattr__(self,"enu_origin",finite_point(self.enu_origin))
        object.__setattr__(self,"ned_origin",finite_point(self.ned_origin))
        if not self.epoch or not math.isfinite(self.yaw_delta):
            raise ValueError("a qualified yaw and estimator epoch are required")

    @classmethod
    def from_observation(cls, *, survey_origin, local_ground_down, stereo_enu,
                         vision_ned, yaw_delta, epoch):
        e,n,_=finite_point(stereo_enu)
        local=finite_point(vision_ned)
        dn,de=rotate_en_to_ne(e-survey_origin[0],n-survey_origin[1],yaw_delta)
        # The runtime ground altitude is known independently of this XY fit.
        return cls(survey_origin,(local[0]-dn,local[1]-de,local_ground_down),yaw_delta,epoch)

    def verify_epoch(self,epoch):
        if epoch!=self.epoch:
            raise ValueError("H-pad transform belongs to a different estimator epoch")

    def to_ned(self,point,*,epoch):
        self.verify_epoch(epoch)
        e,n,u=finite_point(point)
        enu=self.enu_origin
        ned=self.ned_origin
        dn,de=rotate_en_to_ne(e-enu[0],n-enu[1],self.yaw_delta)
        return ned[0]+dn,ned[1]+de,ned[2]-(u-enu[2])

    def to_enu(self,point,*,epoch):
        self.verify_epoch(epoch)
        n,e,d=finite_point(point)
        enu=self.enu_origin
        ned=self.ned_origin
        dn,de=n-ned[0],e-ned[1]
        c,s=math.cos(self.yaw_delta),math.sin(self.yaw_delta)
        return enu[0]-s*dn+c*de,enu[1]+c*dn+s*de,enu[2]-(d-ned[2])

    def yaw_to_ned(self,yaw_enu,*,epoch):
        self.verify_epoch(epoch)
        return math.remainder(math.pi/2-yaw_enu+self.yaw_delta,math.tau)
