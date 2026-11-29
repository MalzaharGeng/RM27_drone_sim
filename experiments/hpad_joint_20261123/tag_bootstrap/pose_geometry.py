"""Shared ENU tag geometry and fail-closed IPPE selection."""
import math
import cv2
import numpy as np

FLU_FRD = np.diag([1., -1., -1.])
FRONT_K = np.array([[470.87,0,480.],[0,470.87,360.],[0,0,1.]])
# tag-to-survey, tag center, camera-to-body, optical center in body, black edge
FRONT = (np.array([[0.,0.,-1.],[-1.,0.,0.],[0.,1.,0.]]), np.array([13.896631,6.502968,2.25]),
         np.array([[0.,0.,1.],[-1.,0.,0.],[0.,-1.,0.]]), np.array([.0485,.025,-.0057]), .144)
DOWN = (np.array([[0.,1.,0.],[-1.,0.,0.],[0.,0.,1.]]), np.array([13.142631,7.032968,1.9203]),
        np.array([[0.,-1.,0.],[-1.,0.,0.],[0.,0.,-1.]]), np.array([.026,0.,-.0336]), .136)

def rotation(q):
    q = np.asarray(q, dtype=float)
    if not np.isfinite(q).all() or abs(float(np.linalg.norm(q)) - 1.) > .02:
        return None
    w,x,y,z = q / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
                     [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
                     [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])

def yaw_matrix(yaw):
    c,s=math.cos(yaw),math.sin(yaw)
    return np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])

def pixels(hit, width, height):
    if hit is None or hit["hamming"] != 0 or hit["margin"] < 35:
        return None
    p = np.asarray(hit["lb-rb-rt-lt"], dtype=float)[::-1].copy()
    edge = float(np.min(np.column_stack((p, np.array([width-1,height-1])-p))))
    return p if np.isfinite(edge) and edge >= 20 else None

def angles(r, prior):
    # When unaligned only gravity is observable in the survey frame.
    v = r[2] @ prior if prior.ndim == 1 else (np.trace(r.T @ prior)-1)*.5
    return math.degrees(math.acos(np.clip(v, -1., 1.)))

def select(tag, pix, k, distortion, prior, other_pix=None):
    r_wt,p_wt,r_bc,p_bc,size = tag
    a = size/2
    obj = np.array([[-a,a,0.],[a,a,0.],[a,-a,0.],[-a,-a,0.]])
    _,rvecs,tvecs,_ = cv2.solvePnPGeneric(obj,pix,k,distortion,flags=cv2.SOLVEPNP_IPPE_SQUARE)
    candidates, accepted = [], []
    for rv,tv in zip(rvecs,tvecs):
        r_ct = cv2.Rodrigues(rv)[0]; p_ct = tv.ravel()
        r_wc = r_wt @ r_ct.T; p_wc = p_wt-r_wc @ p_ct
        r = r_wc @ r_bc.T; p = p_wc-r @ p_bc
        if (not np.isfinite(p).all() or np.min((obj @ r_ct.T+p_ct)[:,2])<=0
                or r_wt[:,2] @ (p_wc-p_wt)<=0):
            continue
        project = cv2.projectPoints(obj,rv,tv,k,distortion)[0].reshape(4,2)
        err = np.sqrt(np.mean(np.sum((project-pix)**2,axis=1)))
        other_err = None
        if other_pix is not None:
            right_tv = tv.reshape(3,1) - np.array([[.05],[0.],[0.]])
            project = cv2.projectPoints(obj,rv,right_tv,k,distortion)[0].reshape(4,2)
            other_err = np.sqrt(np.mean(np.sum((project-other_pix)**2,axis=1)))
        angle = angles(r,prior)
        candidates.append([round(float(err),4), None if other_err is None else round(float(other_err),4),
                           round(angle,4), [float(v) for v in p]])
        if err<=1.5 and (other_err is None or other_err<=1.5) and angle<=5.:
            accepted.append((p,r))
    decision = "accepted" if len(accepted)==1 else "ambiguous" if accepted else "no_branch"
    return decision, candidates, accepted[0] if len(accepted)==1 else None
