"""Short relative position measurement from the existing downward camera."""
from pathlib import Path
import math
import json
import cv2
import numpy as np

DOWN_R = np.array([[0.,-1.,0.],[-1.,0.,0.],[0.,0.,-1.]])
DOWN_ARM = np.array([.026,0.,-.0336])


def ground_points(pix, k, r, height):
    rays=np.column_stack((pix,np.ones(len(pix))))@np.linalg.inv(k).T
    rays=rays@(r@DOWN_R).T
    if (rays[:,2]>-.4).any():
        return None
    camera_height=height+(r@DOWN_ARM)[2]
    return rays[:,:2]*(-camera_height/rays[:,2:3])+(r@DOWN_ARM)[:2]


class DownHold:
    def __init__(self,directory):
        self.directory=Path(directory)
        self.reference=None
        self.orb=cv2.ORB_create(nfeatures=1800,fastThreshold=13)
        self.matcher=cv2.BFMatcher(cv2.NORM_HAMMING)

    def update(self, t, rx, raw, k, r, epoch):
        marker=self.directory/"return_turn_height.json"
        if not marker.is_file():
            return
        try:
            v=json.loads(marker.read_text())
            height=float(v["height"])
            if not (v["epoch"]==epoch and 0<=t-v["begin_us"] and abs(t-v["sim_us"])<=240_000
                    and 1.05<=height<=2.7 and np.isfinite(r).all()):
                return
        except (OSError,TypeError,ValueError,KeyError):
            return
        image=np.frombuffer(raw,np.uint8).reshape((800,1280))
        mask=np.zeros_like(image)
        # Stay close to the floor directly below the aircraft. The wider
        # image also sees risers and raised arena objects.
        cv2.circle(mask,(640,400),275,255,-1)
        keys,des=self.orb.detectAndCompute(image,mask)
        if des is None or len(keys)<30:
            return
        xy=ground_points(np.asarray([p.pt for p in keys]),k,r,height)
        if xy is None:
            return
        if self.reference is None:
            self.reference=(t,des,xy,height)
            self.write(t,rx,epoch,(0.,0.,0.),len(keys),0.,0.,True)
            return
        start,base,a,ref_height=self.reference
        pairs=self.matcher.knnMatch(base,des,k=2)
        candidates=[m for pair in pairs if len(pair)==2 for m,n in [pair] if m.distance<.77*n.distance]
        if len(candidates)<22:
            return
        source=np.asarray([xy[m.trainIdx] for m in candidates],np.float32)
        target=np.asarray([a[m.queryIdx] for m in candidates],np.float32)
        fit,inlier=cv2.estimateAffinePartial2D(source,target,method=cv2.RANSAC,
            ransacReprojThreshold=.045,maxIters=800,confidence=.995,refineIters=12)
        if fit is None:
            return
        good=inlier.ravel()!=0
        scale=math.hypot(fit[0,0],fit[1,0])
        yaw=math.atan2(fit[1,0],fit[0,0])
        if good.sum()<22 or good.mean()<.60 or not .84<=scale<=1.16 or abs(yaw)>.10:
            return
        error=np.linalg.norm(source@fit[:,:2].T+fit[:,2]-target,axis=1)
        spread=float(np.median(error[good]))
        coverage=float(min(np.ptp(target[good],axis=0)))
        txy=fit[:,2]+(scale-1.)*(r@DOWN_ARM)[:2]
        measured_height=height+(scale-1.)*(height+(r@DOWN_ARM)[2])
        if coverage<.26 or spread>.033 or np.linalg.norm(txy)>.8 or abs(measured_height-ref_height)>.40:
            return
        self.write(t,rx,epoch,tuple(float(v) for v in (*txy,measured_height-ref_height)),
                   int(good.sum()),spread,coverage,False)

    def write(self,t,rx,epoch,xy,count,spread,coverage,first):
        row=dict(exposure_us=t,rx_mono_us=rx,epoch=epoch,offset_enu_m=xy[:2],height_change_m=xy[2],inliers=count,
                 median_residual_m=spread,coverage_m=coverage,reference_us=self.reference[0],first=first)
        p=self.directory/"turn_down_hold.json"
        tmp=p.with_suffix(".tmp")
        tmp.write_text(json.dumps(row,allow_nan=False)+"\n")
        tmp.replace(p)
        with (self.directory/"turn_down_hold.jsonl").open("a") as f:
            f.write(json.dumps(row,allow_nan=False)+"\n")
