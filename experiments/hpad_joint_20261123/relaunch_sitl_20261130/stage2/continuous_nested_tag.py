"""Measure a concentric outer/inner AprilTag as the same H-pad reference."""
from dataclasses import dataclass
import math

import cv2
import numpy as np

from acceptance import DOWN_TAG_MAX_REPROJECTION_PX
from continuous_down_pose import select_down_pose
from continuous_nested_world import OUTER_PITCH, INNER_PITCH, SIZE_SCALE

OUTER = ("tagCustom48h12",5)
INNER = ("tag36h11",0)
CODES = ((OUTER,6*OUTER_PITCH*SIZE_SCALE),(INNER,8*INNER_PITCH*SIZE_SCALE))


@dataclass(frozen=True)
class Observation:
    layer: str
    family: str
    tag_id: int
    hit: object
    corners: np.ndarray
    pose: object


class NestedTag:
    def __init__(self, factory, outer_fallback):
        self.detect = [factory(name,threads=1,maxhamming=0,decimate=1.) for (name,_),_ in CODES]
        self.outer_fallback = outer_fallback
        self.inner_chosen = False
        self.qualified = 0
        self.last_good = None

    @staticmethod
    def constrained(tag,pix,k,distortion,prior):
        """The nested inner marker can remain visible well inside the old depth range."""
        rw,tw,rc,tc,size=tag
        rct=(prior @ rc).T @ rw
        obj=size/2*np.array([[-1.,1.,0.],[1.,1.,0.],[1.,-1.,0.],[-1.,-1.,0.]])
        rotated=obj @ rct.T
        uv=cv2.undistortPoints(pix.reshape(4,1,2),k,distortion).reshape(4,2)
        matrix=np.tile(np.eye(3)[:2],(4,1))
        matrix[:,2]=-uv.ravel()
        t,_,rank,_=np.linalg.lstsq(matrix,(uv*rotated[:,2:3]-rotated[:,:2]).ravel(),rcond=None)
        if rank!=3 or not np.isfinite(t).all() or not .025<=min(t[2]+rotated[:,2]) or t[2]>3.8:
            return None
        pos=tw-(prior @ rc) @ t-prior @ tc
        return (pos,prior) if pos[2]>tw[2] else None

    @staticmethod
    def detect_in_view(detector, image, ident, *, try_full):
        # This sightline is centered by the existing H-pad staging check.
        # The ROI is a fast path only; its margins never replace real image margins.
        y,x=144,384
        region=image[y:-y,x:-x].copy()
        views=((region,(x,y)),(image,(0,0))) if try_full else ((region,(x,y)),)
        for frame,origin in views:
            for found in detector.detect(frame):
                if found["id"]!=ident or found["hamming"]!=0:
                    continue
                corners=np.array(found["lb-rb-rt-lt"],dtype=float)
                if origin!=(0,0) and np.min(np.column_stack(
                        (corners,np.array([frame.shape[1]-1,frame.shape[0]-1])-corners)))<12.:
                    continue
                hit=dict(found)
                hit["lb-rb-rt-lt"]=corners+origin
                return hit
        return None

    def solve(self,raw,geometry,calib,prior,stamp,select,pixels):
        image=np.frombuffer(raw,np.uint8).reshape((800,1280))
        found=[None,None]
        # Solve the inner code first; after its handoff, the outer code is
        # useful only while also present without an expensive fallback search.
        for index in (1,0):
            layer=("outer","inner")[index]
            det=self.detect[index]
            (family,ident),edge=CODES[index]
            hit=self.detect_in_view(det,image,ident,try_full=(index==1 or not self.inner_chosen or found[1] is None))
            pix=pixels(hit,image.shape[1],image.shape[0])
            if pix is None:
                continue
            tag=(*geometry[:4],edge)
            _,_,visual=select(tag,pix,*calib,prior)
            coeff=self.constrained if layer=="inner" else self.outer_fallback
            pose=select_down_pose(tag,pix,*calib,visual,
                fallback=lambda:coeff(tag,pix,*calib,prior),max_px=DOWN_TAG_MAX_REPROJECTION_PX)
            found[index]=Observation(layer,family,ident,hit,pix,pose) if pose else None
        return self.choose(stamp,*found),found

    def choose(self,stamp,outer,inner):
        overlap=outer is not None and inner is not None and (
            math.dist(outer.pose.position,inner.pose.position)<=.045
            and abs(math.remainder(self.yaw(outer)-self.yaw(inner),math.tau))<=.10)
        if overlap:
            if self.last_good is None or not 0<stamp-self.last_good<=200_000:
                self.qualified=0
            self.qualified+=1
            self.last_good=stamp
            self.inner_chosen |= self.qualified>=4
        else:
            self.qualified=0
            self.last_good=None
        if self.inner_chosen:
            if inner is not None and (outer is None or overlap):
                return inner
            # Do not replace an accepted inner measurement with a discrepant
            # pose from the other layer; trigger the existing observation hold.
            return None
        return outer

    @staticmethod
    def yaw(observation):
        r=observation.pose.rotation
        return math.atan2(r[1,0],r[0,0])
