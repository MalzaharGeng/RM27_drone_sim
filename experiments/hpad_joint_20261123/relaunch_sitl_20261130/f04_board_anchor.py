"""Pose from the existing f04 chessboard and calibrated binocular images.

The board geometry is frozen with the f04 world. No Gazebo pose is consumed.
"""
import json
import math
from pathlib import Path
import sys
import time

import cv2
import numpy as np

from bootstrap_reference import LEFT_OPTICAL_TO_FLU, rotation

BOARD=np.array([25.524,8.065,1.392])
K=np.array([[470.87,0.,480.],[0.,470.87,360.],[0.,0.,1.]])
LEVER=(np.array([.0485,.025,-.0057]),np.array([.0485,-.025,-.0057]))
TILT=-.862514
R_BOARD=np.array([[math.cos(TILT),0.,math.sin(TILT)],[0.,1.,0.],[-math.sin(TILT),0.,math.cos(TILT)]])
BOARD_POINTS=np.array([[x,y,.0044] for y in (.034,0.,-.034) for x in (-.034,0.,.034)])@R_BOARD.T+BOARD
CELL_POINTS=np.array([[x,y,.0044] for y in (.051,.017,-.017,-.051)
                      for x in (-.051,-.017,.017,.051)])@R_BOARD.T+BOARD
DARK=np.array([(i+j)%2==0 for i in range(4) for j in range(4)])
PIX_FLAGS=cv2.CALIB_CB_NORMALIZE_IMAGE
MAX_SIM_AGE=.20
MAX_PRIOR_DIFFERENCE_M=.235


def body_rotation(q,yaw_delta):
    c,s=math.cos(yaw_delta),math.sin(yaw_delta)
    return np.array([[-s,c,0],[c,s,0],[0,0,-1]])@rotation(q)@np.diag([1,-1,-1])


def project(points):
    return points[:,:2]/points[:,2:3]*K[0,0]+K[:2,2]


def has_pattern(image,normalized):
    pixels=np.rint(normalized).astype(int)
    if any(not (2<=x<958 and 2<=y<718) for x,y in pixels):
        return False
    values=np.array([np.median(image[y-1:y+2,x-1:x+2]) for x,y in pixels])
    return bool(values[~DARK].min()-values[DARK].max()>=40.)


def eye_pose(image,prior,r_body,eye,search_prior=None):
    camera_to_enu=r_body@LEFT_OPTICAL_TO_FLU
    arm=r_body@LEVER[eye]
    relative=(BOARD_POINTS-BOARD)@camera_to_enu
    seeded=search_prior is not None
    predicted=(BOARD_POINTS-(search_prior if seeded else prior)-arm)@camera_to_enu
    if not .23<min(predicted[:,2]) or max(predicted[:,2])>2.0:
        return None
    guess=project(predicted)
    inner_width=float(np.ptp(guess[:,0]))
    inner_height=float(np.ptp(guess[:,1]))
    if min(inner_width,inner_height)<12 or image.shape!=(720,960):
        return None
    # Bound the image search to the measured neighborhood of the frozen board.
    pad=max(32,min(180,round(95/predicted[4,2])))
    x0,y0=np.maximum(0,np.floor(guess.min(axis=0)).astype(int)-pad)
    x1,y1=np.minimum((960,720),np.ceil(guess.max(axis=0)).astype(int)+pad)
    if x1-x0<25 or y1-y0<25:
        return None
    cell_rel=(CELL_POINTS-BOARD)@camera_to_enu

    def candidates(grids):
        solutions=[]
        for grid in grids:
            p=grid.reshape(9,2)
            uv=(p-K[:2,2])/K[0,0]
            a=np.zeros((18,3))
            a[::2,0]=1; a[1::2,1]=1; a[:,2]=-uv.ravel()
            shift,*_=np.linalg.lstsq(a,(uv*relative[:,2:3]-relative[:,:2]).ravel(),rcond=None)
            cam=relative+shift
            if min(cam[:,2])<=.2:
                continue
            residual=float(np.sqrt(np.mean(np.sum((project(cam)-p)**2,axis=1))))
            body=BOARD-camera_to_enu@shift-arm
            if (residual<=1.20 and math.dist(body,prior)<=MAX_PRIOR_DIFFERENCE_M
                    and has_pattern(image,project(cell_rel+shift))):
                solutions.append((residual,body))
        return solutions[0] if len(solutions)==1 else None

    # A recent binocular fix is a search hint only. Refine all nine
    # predicted crossings and independently verify all 16 cell colors.
    if seeded and np.all((guess>[12,12])&(guess<[948,708])):
        win=int(max(4,min(9,min(inner_width,inner_height)/6)))
        p=cv2.cornerSubPix(image,guess.astype(np.float32).reshape(9,1,2),(win,win),(-1,-1),
                          (cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_MAX_ITER,25,.015))
        out=candidates((p,))
        if out is not None:
            return out

    # An unseeded acquisition, or loss of the subpixel tracker, solves
    # the complete grid. Both a close crop and a larger crop are tried
    # because this existing pattern lacks a separate white border.
    for factor in (.63,1.):
        s=round(pad*factor)
        x0,y0=np.maximum(0,np.floor(guess.min(axis=0)).astype(int)-s)
        x1,y1=np.minimum((960,720),np.ceil(guess.max(axis=0)).astype(int)+s)
        if x1-x0<25 or y1-y0<25:
            continue
        ok,pix=cv2.findChessboardCornersSB(image[y0:y1,x0:x1],(3,3),PIX_FLAGS)
        if ok:
            pixels=pix.reshape((3,3,2)).astype(float)+[x0,y0]
            rotations=(np.rot90(pixels,i) for i in range(4))
            out=candidates(grid for q in rotations for grid in (q,q[:,::-1]))
            if out is not None:
                return out
    return None


def body_pose(images,prior,r_body,search_prior=None):
    out=[eye_pose(image,np.asarray(prior),r_body,i,search_prior) for i,image in enumerate(images)]
    if any(x is None for x in out):
        return None
    err=[q[0] for q in out]
    x,y=(q[1] for q in out)
    gap=math.dist(x,y)
    if gap>.037:
        return None
    return dict(enu=((x+y)/2).tolist(),eye_gap_m=gap,reprojection_px=err)


def atomic_json(path,value):
    tmp=path.with_suffix(".tmp")
    tmp.write_text(json.dumps(value,allow_nan=False))
    tmp.replace(path)


def load_json(path):
    try:
        return json.loads(path.read_text())
    except (OSError,ValueError):
        return None


def worker(directory):
    from collections import deque
    from gz.msgs.image_pb2 import Image
    from gz.transport import Node

    cv2.setNumThreads(1)
    node=Node()
    frames=[deque(maxlen=3),deque(maxlen=3)]
    seen=[deque(maxlen=6),deque(maxlen=6)]
    base="/world/rm27_world/model/Drone-Harrier/link/cam_"
    topics=[f"{base}{s}_link/sensor/cam_{s}/image" for s in ("left","right")]

    def recv(i,msg):
        stamp=msg.header.stamp.sec*1_000_000+msg.header.stamp.nsec//1000
        if stamp<=0 or not (msg.width==960 and msg.height==720 and msg.step in (960,2880)):
            return
        seen[i].append(stamp)
        if not (directory/"board_prior.json").exists():
            return
        raw=np.frombuffer(msg.data,dtype=np.uint8).reshape(msg.height,msg.step)
        if msg.step==msg.width:
            gray=raw
        elif msg.step==3*msg.width:
            gray=cv2.cvtColor(raw.reshape(720,960,3),cv2.COLOR_RGB2GRAY)
        else:
            return
        frames[i].append((stamp,gray,time.monotonic()))

    for i,topic in enumerate(topics):
        if not node.subscribe(Image,topic,lambda m,i=i:recv(i,m)):
            raise RuntimeError(f"camera unavailable: {topic}")
    deadline=time.monotonic()+5.
    while time.monotonic()<deadline:
        both=set(tuple(seen[0])) & set(tuple(seen[1]))
        if both:
            with (directory/"board_camera_ready").open("x") as f:
                f.write(f"{max(both)} paired exposure us, 960x720\n")
            break
        time.sleep(.04)
    else:
        raise RuntimeError("no same-exposure left/right calibration-size images")
    last=0
    search=None
    samples_saved=set()
    with (directory/"board_camera_observations.jsonl").open("x",buffering=1) as log:
        while True:
            time.sleep(.019)
            prior=load_json(directory/"board_prior.json")
            if not prior or not prior.get("active"):
                continue
            if not 0<=time.monotonic()-prior["mono"]<=.28:
                continue
            left=tuple(frames[0]); right={f[0]:f for f in tuple(frames[1])}
            pair=next(((a,right[a[0]]) for a in reversed(left) if a[0] in right and a[0]>last),None)
            if not pair:
                continue
            sim_us=pair[0][0]
            if not -15_000<=sim_us-prior["sim_us"]<=80_000:
                continue
            if time.monotonic()-max(p[2] for p in pair)>.16:
                continue
            last=sim_us
            dt=(sim_us-prior["sim_us"])*1e-6
            p0=[a+dt*b for a,b in zip(prior["enu"],prior["velocity"])]
            rotation_enu=body_rotation(prior["q"],prior["delta"])
            images=[p[1] for p in pair]
            hint=(np.asarray(p0)+search[2] if search and search[0]==prior["epoch"]
                  and 0<sim_us-search[1]<=550_000 else None)
            result=body_pose(images,p0,rotation_enu,hint)
            if result:
                search=(prior["epoch"],sim_us,np.asarray(result["enu"])-p0)
            elif p0[0]>24.1:
                bucket=sim_us//1_000_000
                if bucket not in samples_saved and len(samples_saved)<12:
                    samples_saved.add(bucket)
                    for eye,img in zip(("left","right"),images):
                        cv2.imwrite(str(directory/f"board_rejected_{sim_us}_{eye}.png"),img)
            row=dict(exposure_us=sim_us,prior_us=prior["sim_us"],prior_enu=p0,epoch=prior["epoch"],
                     hinted=hint is not None,mono=time.monotonic(),result=result)
            log.write(json.dumps(row,allow_nan=False)+"\n")
            if result:
                atomic_json(directory/"board_observation.json",row)


if __name__=="__main__":
    worker(Path(sys.argv[1]))
