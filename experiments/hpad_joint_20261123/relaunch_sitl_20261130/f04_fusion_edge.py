"""Associate the first healthy fusion flag with same-or-newer PX4 local state."""
import math


class FusionEdge:
    def __init__(self):
        self.floor=None
        self.last=None

    def step(self,flag_us,enabled,state,locked=None):
        # state: publication time, sample time, pose, yaw, counters, valid.
        if self.floor is not None and not enabled:
            return False,"px4_visual_fusion_interrupted"
        if state and locked is not None and state[4]!=locked:
            return False,"px4_reference_reset_after_registration"
        if not enabled:
            return False,None
        if self.floor is None:
            self.floor=flag_us
        if not state or not state[5] or state[0]<self.floor:
            return False,None
        _,t,xyz,yaw,epoch,_=state
        if self.last:
            prior_t,prior_xyz,prior_yaw,prior_epoch=self.last
            if epoch!=prior_epoch:
                return False,"px4_position_or_heading_jump"
            if t>prior_t:
                dt=(t-prior_t)*1e-6
                if (math.dist(xyz,prior_xyz)>.075+2.*dt
                        or abs(math.remainder(yaw-prior_yaw,math.tau))>.08+2.*dt):
                    return False,"px4_position_or_heading_jump"
            elif t<prior_t:
                return False,"px4_position_sample_out_of_order"
        self.last=(t,xyz,yaw,epoch)
        return True,None
