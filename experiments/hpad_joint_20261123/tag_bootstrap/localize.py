"""SITL tag localization from actual images and PX4 attitude; no truth input."""
from collections import OrderedDict, deque
import csv
import json
import math
import os
from pathlib import Path
import signal
import sys
from threading import Lock
import time

import apriltag
import cv2
from gz.msgs.camera_info_pb2 import CameraInfo
from gz.msgs.clock_pb2 import Clock
from gz.msgs.image_pb2 import Image
from gz.transport import Node as GzNode
import numpy as np
from px4_msgs.msg import VehicleAttitude
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from pose_geometry import DOWN, FLU_FRD, FRONT, FRONT_K, pixels, rotation, select, yaw_matrix

class Localizer:
    def __init__(self, directory):
        self.dir = directory
        self.lock = Lock()
        self.clock = deque(maxlen=300)
        self.imu = deque(maxlen=300)
        self.pending = {}
        self.calib = OrderedDict()
        self.next_sample = {}
        self.history = deque()
        self.ground = deque(maxlen=8)
        self.reference = None
        self.align = None
        self.epoch = None
        self.last_output = None
        self.det = apriltag.apriltag("tag36h11", threads=1, maxhamming=0, decimate=1.0)
        self.gz = GzNode()
        self.ros = rclpy.create_node("hpad_tag_bootstrap")
        ver = getattr(VehicleAttitude, "MESSAGE_VERSION", 0)
        self.ros.create_subscription(VehicleAttitude, "/fmu/out/vehicle_attitude"+(f"_v{ver}" if ver else ""),
                                     self.attitude, QoSProfile(depth=12,reliability=ReliabilityPolicy.BEST_EFFORT))
        root = "/world/rm27_world/model/Drone-Harrier/link"
        assert self.gz.subscribe(Clock,"/world/rm27_world/clock",self.on_clock)
        for side in ("left","right"):
            topic = f"{root}/cam_{side}_link/sensor/cam_{side}/image"
            assert self.gz.subscribe(Image, topic, lambda m,side=side: self.on_image(side,m))
        topic = root+"/base_link/sensor/ov9281_down/"
        assert self.gz.subscribe(Image,topic+"image",lambda m: self.on_image("down",m))
        assert self.gz.subscribe(CameraInfo,topic+"camera_info",self.on_info)
        self.csv = (directory/"tag_localizer.csv").open("w", newline="", buffering=1)
        self.writer = csv.writer(self.csv)
        self.writer.writerow(("exposure_us","capture_wall_us","receipt_mono_us","camera","detected","attitude_delta_us",
                              "decision","candidates","p_enu","reference_enu","epoch"))

    @staticmethod
    def us(stamp):
        return stamp.sec*1_000_000+stamp.nsec//1000

    def on_clock(self,m):
        s,w=self.us(m.sim),self.us(m.system)
        with self.lock:
            self.clock.append((s,w))

    def on_image(self,k,m):
        expected = (1280,800,1) if k=="down" else (960,720,3)
        w,h,c = expected
        if (m.width,m.height)!=(w,h):
            return
        t=self.us(m.header.stamp)
        with self.lock:
            # Both front views use the same exact-stamp sampling grid with
            # one exposure per bin; the downward image is sampled separately.
            bucket=t//(80_000 if k=="down" else 100_000)
            if bucket <= self.next_sample.get(k,-1):
                return
            b=m.data
            if len(b)!=w*h*c:
                return
            self.next_sample[k]=bucket
            self.pending[k]=(t,time.monotonic_ns()//1000,b)

    def on_info(self,m):
        if (m.width,m.height)!=(1280,800) or len(m.intrinsics.k)!=9:
            return
        with self.lock:
            self.calib[self.us(m.header.stamp)] = (np.asarray(m.intrinsics.k).reshape(3,3),
                                                    np.asarray(m.distortion.k) if m.distortion.k else None)
            while len(self.calib)>45:
                self.calib.popitem(last=False)

    def attitude(self,m):
        r=rotation(m.q)
        if r is not None and m.timestamp_sample > 1_500_000_000_000_000:
            self.imu.append((int(m.timestamp_sample),r,int(m.quat_reset_counter)))

    def pop(self):
        with self.lock:
            out = []
            if "left" in self.pending and "right" in self.pending:
                a,b = self.pending["left"],self.pending["right"]
                if a[0]==b[0]:
                    out.append(("front",a,b[2],None))
                    del self.pending["left"], self.pending["right"]
            if "down" in self.pending:
                a=self.pending["down"]
                if a[0] in self.calib or time.monotonic_ns()//1000-a[1]>25_000:
                    del self.pending["down"]
                    out.append(("down",a,None,self.calib.get(a[0])))
            return out

    def hit(self, b, down):
        g=(np.frombuffer(b,np.uint8).reshape((800,1280)) if down else
           cv2.cvtColor(np.frombuffer(b,np.uint8).reshape((720,960,3)),cv2.COLOR_RGB2GRAY))
        ident=0 if down else 1
        hit=next((x for x in self.det.detect(g) if x["id"]==ident and x["hamming"]==0),None)
        return hit, pixels(hit,g.shape[1],g.shape[0])

    def handle(self,key,entry,right,calib):
        t,rx,b=entry
        with self.lock:
            nearest = min(self.clock,key=lambda pair:abs(pair[0]-t),default=None)
        wall = nearest[1]+t-nearest[0] if nearest and abs(nearest[0]-t)<=8_000 else None
        a = min(self.imu,key=lambda a:abs(a[0]-wall),default=None) if wall else None
        dt = a[0]-wall if a else None
        down=key=="down"
        h,pix=self.hit(b,down)
        rp=self.hit(right,False)[1] if right is not None and h is not None else None
        result=None
        candidates=[]
        if h is None:
            decision="no_tag"
        elif pix is None or not down and rp is None:
            decision="image_quality_or_no_stereo"
        elif a is None or abs(dt)>20_000:
            decision="no_exposure_attitude"
        elif down and (calib is None or self.align is None):
            decision="no_calibration_or_heading_reference"
        elif self.epoch is not None and a[2]!=self.epoch:
            decision="attitude_reset"
        else:
            r=a[1] @ FLU_FRD
            prior=(self.align @ r if self.align is not None
                   else np.array([0.,0.,-1.]) @ r)
            decision,candidates,result=select(DOWN if down else FRONT, pix,
                                             *(calib if down else (FRONT_K,None)),
                                             prior,rp)
        if result is not None:
            p,r=result
            if self.reference is None and not down:
                if self.ground and a[2]!=self.ground[-1][2]:
                    self.ground.clear()
                self.ground.append((t,p,a[2]))
                if len(self.ground)>=6 and 0.4 <= (t-self.ground[0][0])*1e-6 <= 1.2:
                    ps=np.array([x[1] for x in self.ground])
                    med=np.median(ps,axis=0)
                    if np.max(np.linalg.norm(ps-med,axis=1))<=.015:
                        self.reference=med
                        # Map NED to ENU with proper up, keeping world yaw aligned.
                        # The intermediate NED->up flip pairs with a horizontal reflection:
                        # use measured body-to-world heading to align the standard NED->ENU rotation.
                        n_to_e=np.array([[0.,1.,0.],[1.,0.,0.],[0.,0.,-1.]])
                        rr=n_to_e @ a[1]
                        yaw_corr=math.atan2(r[1,0],r[0,0])-math.atan2(rr[1,0],rr[0,0])
                        self.align=yaw_matrix(yaw_corr) @ n_to_e
                        self.epoch=a[2]
            if self.reference is not None:
                decision=self.output(t,rx,key,p,r)
        else:
            p=None
        self.writer.writerow((t,wall,rx,key,int(h is not None),dt,decision,json.dumps(candidates),
                              '' if p is None else json.dumps(p.tolist()),
                              '' if self.reference is None else json.dumps(self.reference.tolist()),self.epoch))

    def output(self,t,rx,key,p,r):
        if self.last_output and (t <= self.last_output[0]):
            return "accepted_reordered"
        if self.last_output:
            last,old_key,old_pos=self.last_output
            dt=(t-last)*1e-6
            if dt < .32 and np.linalg.norm(p-old_pos)>.08+2.*dt:
                return "pose_jump"
            if old_key!=key or dt>.22:
                self.history.clear()
        self.history.append((t,p))
        while self.history and t-self.history[0][0]>420_000:
            self.history.popleft()
        v=None
        if len(self.history)>=3 and t-self.history[0][0]>=140_000:
            x=np.array([(stamp-t)*1e-6 for stamp,_ in self.history])
            x-=x.mean()
            v=(x @ np.asarray([pose for _,pose in self.history]))/float(x@x)
            if np.linalg.norm(v)>2.0:
                v=None
        self.last_output=t,key,p
        data=dict(exposure_us=t,rx_mono_us=rx,camera=key,frame="hpad_survey_ENU",epoch=self.epoch,
                  xyz=p.tolist(),origin=self.reference.tolist(),velocity=None if v is None else v.tolist(),
                  yaw=math.atan2(r[1,0],r[0,0]))
        tmp=self.dir/"tag_pose.tmp"
        tmp.write_text(json.dumps(data))
        os.replace(tmp,self.dir/"tag_pose.json")
        return "published_to_sitl_pilot"

def main():
    cv2.setNumThreads(1)
    rclpy.init()
    l=Localizer(Path(sys.argv[1]))
    run=True
    def stop(*_):
        nonlocal run
        run=False
    signal.signal(signal.SIGTERM,stop); signal.signal(signal.SIGINT,stop)
    print("tag bootstrap observation enabled; no PX4 publisher", flush=True)
    while run and rclpy.ok():
        for _ in range(5):
            rclpy.spin_once(l.ros,timeout_sec=0.)
        for packet in sorted(l.pop(),key=lambda e:e[1][0]):
            l.handle(*packet)
        time.sleep(.003)
    l.csv.close()
    os._exit(0)

if __name__=="__main__":
    main()
