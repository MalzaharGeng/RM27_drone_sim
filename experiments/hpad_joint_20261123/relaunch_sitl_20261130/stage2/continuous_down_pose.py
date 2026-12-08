"""Choose the down Tag pose that the terminal controller can use."""
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class DownPose:
    position: np.ndarray
    rotation: np.ndarray
    reprojection_px: float
    source: str


def reprojection_px(tag, corners, k, distortion, pose):
    rw,tw,rc,tc,size=tag
    p,r=pose
    wc=r @ rc
    rct=wc.T @ rw
    tct=wc.T @ (tw-p-r @ tc)
    half=size/2
    points=np.array([[-half,half,0.],[half,half,0.],[half,-half,0.],[-half,-half,0.]])
    if not (np.isfinite(p).all() and np.isfinite(r).all()
            and np.all((points @ rct.T+tct)[:,2]>0.)):
        return float("inf")
    project=cv2.projectPoints(points,cv2.Rodrigues(rct)[0],tct,k,distortion)[0].reshape(4,2)
    return float(np.sqrt(np.mean(np.sum((project-corners)**2,axis=1))))


def select_down_pose(tag, corners, k, distortion, visual, *, fallback=None, max_px):
    """Trust the already disambiguated visual solution before fixing the attitude."""
    if visual is not None:
        error=reprojection_px(tag,corners,k,distortion,visual)
        if 0.<=error<=max_px:
            return DownPose(*visual,error,"image")
    if fallback is not None:
        pose=fallback()
        if pose is not None:
            error=reprojection_px(tag,corners,k,distortion,pose)
            if 0.<=error<=max_px:
                return DownPose(*pose,error,"attitude_fallback")
    return None


def fit_down_square(tag, corners, k, distortion, prior, *, max_px):
    """Fit surveyed planar corners with measured tilt and image-derived yaw."""
    rw,tw,rc,tc,size=tag
    if prior.shape!=(3,3) or not np.isfinite(prior).all():
        return None
    uv=cv2.undistortPoints(corners.reshape(4,1,2),k,distortion).reshape(4,2)
    rays=np.column_stack((uv,np.ones(4))) @ (prior @ rc).T
    if not np.isfinite(rays).all() or np.any(rays[:,2]>=0.):
        return None
    # Intersect each ray with the tag plane at unit camera height. Correcting
    # yaw rotates those offsets in the surveyed horizontal plane.
    ground=-rays[:,:2]/rays[:,2:3]
    half=size/2
    square=np.array([[-half,half,0.],[half,half,0.],[half,-half,0.],[-half,-half,0.]])
    survey=square @ rw[:2,:].T
    x=ground-ground.mean(axis=0)
    y=survey-survey.mean(axis=0)
    denom=float(np.sum(x*x))
    if denom<=np.finfo(float).eps:
        return None
    a=float(np.sum(x*y))/denom
    b=float(np.sum(x[:,0]*y[:,1]-x[:,1]*y[:,0]))/denom
    height=float(np.hypot(a,b))
    if not .025<=height<=3.8 or abs(np.arctan2(b,a))>np.deg2rad(5.):
        return None
    cam=tw.copy()
    cam[:2]+=survey.mean(axis=0)-np.array([[a,-b],[b,a]]) @ ground.mean(axis=0)
    cam[2]+=height
    c,s=a/height,b/height
    r=np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]]) @ prior
    p=cam-r @ tc
    if p[2]<=tw[2]:
        return None
    error=reprojection_px(tag,corners,k,distortion,(p,r))
    if not 0.<=error<=max_px:
        return None
    return DownPose(p,r,error,"image_yaw_attitude_tilt")

def attitude_translation(tag, pix, k, distortion, prior):
    """With orientation measured by PX4, solve translation from four tag rays."""
    if prior.shape != (3,3) or not np.isfinite(prior).all():
        return None
    r_wt,p_wt,r_bc,p_bc,size=tag
    r_ct=(prior @ r_bc).T @ r_wt
    a=size/2
    obj=np.array([[-a,a,0.],[a,a,0.],[a,-a,0.],[-a,-a,0.]])
    q=obj @ r_ct.T
    uv=cv2.undistortPoints(pix.reshape(-1,1,2),k,distortion).reshape(-1,2)
    A=np.zeros((8,3))
    A[::2,0]=1
    A[1::2,1]=1
    A[:,2]=-uv.ravel()
    t,*_=np.linalg.lstsq(A,(uv*q[:,2:3]-q[:,:2]).ravel(),rcond=None)
    if not np.isfinite(t).all() or not .12<=min(t[2]+q[:,2]) or t[2]>3.8:
        return None
    proj=cv2.projectPoints(obj,cv2.Rodrigues(r_ct)[0],t,k,distortion)[0].reshape(4,2)
    err=np.sqrt(np.mean(np.sum((proj-pix)**2,axis=1)))
    p=p_wt-(prior @ r_bc) @ t-prior @ p_bc
    if err>1.7 or not .20<=p[2]-p_wt[2]<=3.8:
        return None
    return p,prior
