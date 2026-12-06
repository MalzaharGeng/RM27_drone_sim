"""Generate a controlled Gazebo stereo/analytic IMU fixture, without PX4.

This is a fallback when the full flight input cannot be captured. It tests
net visibility at the archived stop pose, with a shared board-local motion
prefix; it cannot reproduce live IMU vibration or prove flight readiness.
"""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import threading
import time
import uuid
import xml.etree.ElementTree as ET

import cv2
import numpy as np

from probe_board_stereo import make_scene, truth_at
from net_ab import ORB, check_visual_only, replay_all

HERE = Path(__file__).resolve().parent
EXP = HERE.parent
STOP = 36.0
HZ = 30
IMU_HZ = 250


def rotation(r, p, y):
    c,s = math.cos, math.sin
    return np.array([[c(y)*c(p), c(y)*s(p)*s(r)-s(y)*c(r), c(y)*s(p)*c(r)+s(y)*s(r)],
                     [s(y)*c(p), s(y)*s(p)*s(r)+c(y)*c(r), s(y)*s(p)*c(r)-c(y)*s(r)],
                     [-s(p), c(p)*s(r), c(p)*c(r)]])


def quat(r,p,y):
    c,s = (math.cos(x/2) for x in (r,p,y)), (math.sin(x/2) for x in (r,p,y))
    a,b,c = c
    d,e,f = s
    return (d*b*c-a*e*f,a*e*c+d*b*f,a*b*f-d*e*c,a*b*c+d*e*f)


def trajectory(t, ground):
    x,y,z,r,p,yaw = ground
    if t>=STOP:
        return np.array(ground)
    u = max(0,min(1,(t-(STOP-6))/6))
    blend = 1-(10*u**3-15*u**4+6*u**5)
    return np.array([x+blend*(.55*math.sin(t*1.7)-.3), y+blend*.35*math.sin(t*1.9),
                     z+blend*(1.28+.22*math.sin(t*1.5)),
                     r+blend*(.09*math.sin(t*1.1)-r),
                     p+blend*(.14*math.sin(t*1.5)-p),
                     yaw+blend*.13*math.sin(t*1.25)])


def imu_at(t, pose, include_accel=True):
    h = .001
    a,b,c = (trajectory(t+x,pose) for x in (-h,0,h))
    rw = rotation(*b[3:])
    linear = (c[:3]+a[:3]-2*b[:3])/(h*h) if include_accel else np.zeros(3)
    skew = rw.T@(rotation(*c[3:])-rotation(*a[3:]))/(2*h)
    return [*(rw.T@(linear+[0,0,9.81])),skew[2,1],skew[0,2],skew[1,0]]


def record_prefix(out, pose, settings):
    helper = out/"render_motion"
    helper.mkdir()
    rec=out/"recording"
    rec.mkdir()
    for side in ("left","right"):
        (rec/side).mkdir()
    (rec/"format.txt").write_text("ORB_SLAM3_STEREO_INPUT_V1\n")
    (rec/"events.csv").write_text("frame,action\n")
    shutil.copyfile(settings,rec/"settings.yaml")
    make_scene(helper,fixed_pose=trajectory(0,pose))
    sdf=helper/"probe.sdf"
    root=ET.parse(sdf)
    for sensor in root.findall("world/model[@name='fixed_ground']/link/sensor"):
        sensor.find("update_rate").text="40"
    root.write(sdf,encoding="utf-8",xml_declaration=True)
    os.environ["GZ_PARTITION"]="rm27_net_prefix_"+uuid.uuid4().hex
    for vendor in ("gz_transport_vendor","gz_msgs_vendor"):
        sys.path.insert(0,f"/opt/ros/lyrical/opt/{vendor}/lib/python")
    from gz.transport import Node
    from gz.msgs.boolean_pb2 import Boolean
    from gz.msgs.image_pb2 import Image
    from gz.msgs.pose_pb2 import Pose
    node=Node()
    event=threading.Condition()
    batches={}
    def callback(side):
        def receive(msg):
            t=msg.header.stamp.sec*1_000_000+msg.header.stamp.nsec//1000
            with event:
                batches.setdefault(t,{})[side]=msg.SerializeToString()
                if len(batches)>20:
                    del batches[min(batches)]
                event.notify_all()
        return receive
    def request(name,msg):
        ok,res=node.request("/world/rm27_world/"+name,msg,type(msg),Boolean,1500)
        return ok and res.data
    def move(xyz):
        cmd=Pose(name="fixed_ground")
        cmd.position.x,cmd.position.y,cmd.position.z=xyz[:3]
        ox,oy,oz,ow=quat(*xyz[3:])
        cmd.orientation.x,cmd.orientation.y,cmd.orientation.z,cmd.orientation.w=ox,oy,oz,ow
        return request("set_pose",cmd)
    def image(raw):
        msg=Image.FromString(raw)
        code=msg.DESCRIPTOR.fields_by_name["pixel_format_type"].enum_type.values_by_number[msg.pixel_format_type].name
        data=np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.step)
        if code=="L_INT8":
            return data[:,:msg.width]
        n=3 if code in ("RGB_INT8","BGR_INT8") else 4
        return cv2.cvtColor(data[:,:msg.width*n].reshape(msg.height,msg.width,n),getattr(cv2,"COLOR_"+code.split("_")[0]+"2GRAY"))
    for side in ("left","right"):
        node.subscribe(Image,"/rm27_probe/fixed_ground/"+side,callback(side))
    with (helper/"gazebo.log").open("w") as log, (rec/"stereo.csv").open("w") as f, (rec/"imu.csv").open("w") as m:
        gz=subprocess.Popen(["gz","sim","-r","-s","--render-engine","ogre",str(sdf)], stdin=subprocess.DEVNULL,
                            stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            deadline=time.monotonic()+70
            while not move(trajectory(0,pose)):
                if gz.poll() is not None or time.monotonic()>deadline:
                    raise RuntimeError("camera fixture did not start")
                time.sleep(.1)
            with event:
                if not event.wait_for(lambda:any(len(v)==2 for v in batches.values()),timeout=45):
                    raise RuntimeError("sensor warmup got no matched exposures: "+str([(t,list(v)) for t,v in batches.items()]))
            frames=csv.writer(f,lineterminator="\n")
            imus=csv.writer(m,lineterminator="\n")
            frames.writerow(("index","timestamp","left","right","imu_count"))
            imus.writerow(("frame","timestamp","ax","ay","az","gx","gy","gz"))
            last_us=-1
            sample=0
            for k in range(round((STOP+60)*HZ)+2):
                t=k/HZ
                if t<STOP or k==round(STOP*HZ):
                    target=trajectory(t,pose)
                    for attempt in range(7):
                        if move(target):
                            break
                        if gz.poll() is not None:
                            raise RuntimeError(f"fixture exited at t={t:.3f}, rc={gz.returncode}")
                        time.sleep(.10)
                    else:
                        raise RuntimeError(f"camera pose rejected at t={t:.3f}")
                    with event:
                        transitional=max(batches,default=last_us)
                        after=transitional+23_000
                        event.wait_for(lambda:any(u>after and len(v)==2 for u,v in batches.items()),timeout=12.)
                        fresh=[u for u,v in batches.items() if u>after and len(v)==2]
                        if not fresh:
                            raise RuntimeError(f"camera evidence gap at t={t:.3f}; received={[(u,list(v)) for u,v in batches.items()]}")
                        last_us=max(fresh)
                        got=batches.pop(last_us)
                        for u in [u for u in batches if u<last_us]:
                            del batches[u]
                    left,right=f"left/{k}.png",f"right/{k}.png"
                    for side,p in (("left",left),("right",right)):
                        if not cv2.imwrite(str(rec/p),image(got[side]),[cv2.IMWRITE_PNG_COMPRESSION,1]):
                            raise RuntimeError("image recording failed")
                count=0
                while sample/IMU_HZ<=t:
                    tt=sample/IMU_HZ
                    imus.writerow((k,tt,*imu_at(tt,pose)))
                    sample+=1
                    count+=1
                frames.writerow((k,t,left,right,count))
                if k%150==0:
                    print("fixture sensor time",t,flush=True)
            (rec/"complete.txt").write_text(str(k+1)+"\n")
        finally:
            if gz.poll() is None:
                os.killpg(gz.pid,signal.SIGTERM)
                try:
                    gz.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(gz.pid,signal.SIGKILL)
                    gz.wait()
    return rec


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("out",type=Path)
    args=p.parse_args()
    out=args.out.resolve()
    out.mkdir(parents=True,exist_ok=False)
    source=EXP/"outbound_sitl/runs/auto_kf_dual_outbound_ground60_a01"
    sim_us=json.loads((source/"outbound_audit.json").read_text())["metrics"]["disarm_sim_us"]+2_000_000
    pose=truth_at(source,sim_us)
    rec=record_prefix(out,pose,ORB/"config/RM27_Harrier_IMU_Stereo_baseline.yaml")
    original,hidden=out/"original_frames",out/"hidden_frames"
    for d,extra in ((original,[]),(hidden,["--without-net",str(original)])):
        cmd=[sys.executable,str(HERE/"probe_board_stereo.py"),str(d),"--pose-run",str(source),"--pose-us",str(sim_us),*extra]
        subprocess.run(cmd, check=True,timeout=90)
    check_visual_only(original,hidden)
    config=dict(scope="board-local camera fixture, no PX4", source=source.name, stationary_pose_enu_xyz_rpy=pose,
                prefix="Gazebo stereo following the same analytical excitation for all branches",
                ground_imu="analytical stationary gravity; no contact vibration", branch_duration_s=60)
    (out/"fixture.json").write_text(json.dumps(config,indent=2)+"\n")
    return replay_all(rec,out,original,hidden,STOP,config,1.0)


if __name__=="__main__":
    raise SystemExit(main())
