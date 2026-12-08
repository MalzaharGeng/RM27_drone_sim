"""Continuous f04 AprilTag observer. Consumes camera and attitude data only."""
from collections import OrderedDict, deque
import csv
import json
import math
import os
from pathlib import Path
import signal
import sys
from threading import Lock, Thread
import time

import apriltag
import cv2
from gz.msgs.camera_info_pb2 import CameraInfo
from gz.msgs.clock_pb2 import Clock
from gz.msgs.image_pb2 import Image
from gz.transport import Node as GzNode
import numpy as np
from px4_msgs.msg import VehicleAttitude, VehicleLandDetected, VehicleStatus
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
# Fixed observer adapted from the f04 Tag bootstrap and stereo observer.
from acceptance import DOWN_TAG_MAX_REPROJECTION_PX
from continuous_down_hold import DownHold
from continuous_down_pose import attitude_translation, select_down_pose
from continuous_nested_tag import NestedTag
from continuous_profile import NESTED_TARGET
from continuous_tag_geometry import REAR_IDENTITY, rear_stereo
from continuous_tag_timing import WAIT_US, match_attitude

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"tag_bootstrap"))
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
        self.history = {}
        self.ground = deque(maxlen=8)
        self.reference = None
        self.turn_hold = DownHold(directory)
        self.nested = (NestedTag(apriltag.apriltag)
                       if os.environ.get("RM27_CONTINUOUS_PROFILE") in NESTED_TARGET else None)
        self.align = None
        self.epoch = None
        self.last_output = None
        self.det = apriltag.apriltag("tag36h11", threads=1, maxhamming=0, decimate=1.0)
        self.gz = GzNode()
        self.ros = rclpy.create_node("hpad_tag_bootstrap")
        ver = getattr(VehicleAttitude, "MESSAGE_VERSION", 0)
        self.ros.create_subscription(VehicleAttitude, "/fmu/out/vehicle_attitude"+(f"_v{ver}" if ver else ""),
                                     self.attitude, QoSProfile(depth=12,reliability=ReliabilityPolicy.BEST_EFFORT))
        self.ever_armed = False
        self.status_stamp = None
        self.landed_stamp = None
        for msg,name,callback in ((VehicleLandDetected,"vehicle_land_detected",self.land_status),
                                  (VehicleStatus,"vehicle_status",self.armed_status)):
            version = getattr(msg,"MESSAGE_VERSION",0)
            self.ros.create_subscription(msg,"/fmu/out/"+name+(f"_v{version}" if version else ""),
                                         callback,QoSProfile(depth=5,reliability=ReliabilityPolicy.BEST_EFFORT))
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

    def armed_status(self,m):
        self.ever_armed |= m.arming_state==VehicleStatus.ARMING_STATE_ARMED
        if m.arming_state==VehicleStatus.ARMING_STATE_DISARMED and not m.failsafe:
            self.status_stamp=time.monotonic()
        else:
            self.status_stamp=None

    def land_status(self,m):
        self.landed_stamp=time.monotonic() if m.landed and m.ground_contact and not m.freefall else None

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
            down_search=(self.dir/"return_tag_search").is_file()
            if down_search:
                # The controller has finished front Tag guidance; don't let a
                # stale stereo job delay the downward solve in this loop.
                self.pending.pop("left",None)
                self.pending.pop("right",None)
            elif "left" in self.pending and "right" in self.pending:
                a,b = self.pending["left"],self.pending["right"]
                if a[0]==b[0]:
                    out.append(("front",a,b[2],None))
                    del self.pending["left"], self.pending["right"]
            if "down" in self.pending:
                a=self.pending["down"]
                age=time.monotonic_ns()//1000-a[1]
                if down_search:
                    near=min(self.clock,key=lambda c:abs(c[0]-a[0]),default=None)
                    wall=near[1]+a[0]-near[0] if near and abs(near[0]-a[0])<=8_000 else None
                    match=match_attitude(wall,tuple(self.imu),epoch=self.epoch,waited_us=age)
                    if match is not None and (a[0] in self.calib or age>=WAIT_US):
                        del self.pending["down"]
                        out.append(("down",a,None,self.calib.get(a[0]),match))
                elif a[0] in self.calib or age>25_000:
                    del self.pending["down"]
                    out.append(("down",a,None,self.calib.get(a[0])))
            return out

    def hit(self, b, down):
        g=(np.frombuffer(b,np.uint8).reshape((800,1280)) if down else
           cv2.cvtColor(np.frombuffer(b,np.uint8).reshape((720,960,3)),cv2.COLOR_RGB2GRAY))
        ident=0 if down else 1
        hit=next((x for x in self.det.detect(g) if x["id"]==ident and x["hamming"]==0),None)
        return hit, pixels(hit,g.shape[1],g.shape[0])

    def handle(self,key,entry,right,calib,match=None):
        t,rx,b=entry
        if key=="front" and (self.dir/"return_tag_search").is_file():
            return
        with self.lock:
            nearest = min(self.clock,key=lambda pair:abs(pair[0]-t),default=None)
        wall = nearest[1]+t-nearest[0] if nearest and abs(nearest[0]-t)<=8_000 else None
        a = min(tuple(self.imu),key=lambda a:abs(a[0]-wall),default=None) if wall else None
        if match is not None:
            wall, a = match.exposure_wall_us, match.sample
        dt = a[0]-wall if a else None
        down=key=="down"
        if down and (self.dir/"return_turn_height.json").is_file():
            if self.align is not None and calib is not None and a is not None and abs(dt)<=20_000:
                prior_turn=self.align @ (a[1] @ FLU_FRD)
                self.turn_hold.update(t,rx,b,calib[0],prior_turn,a[2])
            return
        if down and self.nested is not None:
            if not (self.dir/"return_tag_search").is_file():
                return
            if (calib is None or self.align is None or a is None or abs(dt)>20_000 or a[2]!=self.epoch):
                self.writer.writerow((t,wall,rx,key,0,dt,"nested_unpaired","[]","","",self.epoch))
                return
            prior=self.align @ (a[1] @ FLU_FRD)
            choice,options,detected=self.nested.solve(b,DOWN,calib,prior,t,pixels)
            summary=[dict(layer=o.layer,body_enu=o.pose.position.tolist(),reprojection_px=o.pose.reprojection_px,
                          yaw=self.nested.yaw(o),pose_source=o.pose.source,
                          border_px=float(np.min(np.column_stack((o.corners,np.array([1279,799])-o.corners)))))
                     for o in options if o is not None]
            position=None
            decision="nested_no_qualified_pose"
            if choice is not None:
                position,r=choice.pose.position,choice.pose.rotation
                pix=choice.corners
                self.down_quality=dict(tag_id=choice.tag_id,family=choice.family,hamming=0,
                    margin=float(choice.hit["margin"]),minimum_corner_border_px=float(np.min(np.column_stack(
                    (pix,np.array([1279,799])-pix)))),reprojection_px=choice.pose.reprojection_px,
                    pose_source=choice.pose.source,attitude_match=match.method if match else "legacy_nearest",
                    attitude_bracket_us=match.bracket_us if match else None,
                    tag_layer=choice.layer,corners_px=pix.tolist())
                decision=self.output(t,rx,key,position,r)
            with (self.dir/"nested_observations.jsonl").open("a") as log:
                log.write(json.dumps(dict(exposure_us=t,quality_count=self.nested.qualified,
                          choice=choice.layer if choice else None,options=summary,
                          detected=detected,prior_rotation=prior.tolist(),
                          attitude_bracket_us=match.bracket_us if match else None),allow_nan=False)+"\n")
            self.writer.writerow((t,wall,rx,key,int(any(o is not None for o in options)),dt,decision,
                json.dumps(summary),'' if position is None else json.dumps(position.tolist()),
                json.dumps(self.reference.tolist()),self.epoch))
            return
        h,pix=self.hit(b,down)
        rh,rp=self.hit(right,False) if right is not None and h is not None else (None,None)
        if not down and (self.dir/"return_front_search").is_file():
            found=None
            decision="return_front_unqualified"
            if (h is not None and pix is not None and rp is not None and a is not None and abs(dt)<=20_000
                    and self.align is not None and a[2]==self.epoch):
                prior_front=self.align @ (a[1] @ FLU_FRD)
                solution=rear_stereo(pix,rp,FRONT_K,FRONT[2],FRONT[3],prior_front)
                if solution is not None:
                    found,residual=solution
                    row=dict(exposure_us=t,rx_mono_us=rx,frame="hpad_survey_ENU",camera="front",
                             family="tag36h11",tag_id=1,landmark=REAR_IDENTITY,hamming=0,epoch=self.epoch,
                             origin=self.reference.tolist(),xyz=found.tolist(),stereo_residual_px=residual,
                             margin=min(float(h["margin"]),float(rh["margin"])),
                             attitude_delta_us=dt,yaw=math.atan2(prior_front[1,0],prior_front[0,0]))
                    tmp=self.dir/"return_front_tag.tmp"
                    tmp.write_text(json.dumps(row,allow_nan=False))
                    tmp.replace(self.dir/"return_front_tag.json")
                    with (self.dir/"return_front_tag.jsonl").open("a") as log:
                        log.write(json.dumps(row,allow_nan=False)+"\n")
                    decision="return_rear_stereo"
            self.writer.writerow((t,wall,rx,key,int(h is not None),dt,decision,"[]",
                '' if found is None else json.dumps(found.tolist()),
                '' if self.reference is None else json.dumps(self.reference.tolist()),self.epoch))
            return
        result=None
        candidates=[]
        now=time.monotonic()
        if (h is not None and a is not None and abs(dt)<=20_000 and not down
                and self.epoch is not None and a[2]!=self.epoch and not self.ever_armed
                and self.status_stamp and now-self.status_stamp<2.2
                and self.landed_stamp and now-self.landed_stamp<2.8
                and not (self.dir/"hpad_pairs.json").exists()):
            self.reference=self.align=self.epoch=self.last_output=None
            self.ground.clear()
            self.history.clear()
        if h is None:
            decision="no_tag"
        elif pix is None or not down and rp is None:
            decision="image_quality_or_no_stereo"
        elif a is None or abs(dt)>20_000:
            decision="no_exposure_attitude" if match is None else "no_exposure_attitude:"+match.method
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
        if down and decision in ("accepted","ambiguous","no_branch"):
            fallback = None
            if self.align is not None and (self.dir/"return_tag_search").is_file():
                fallback = lambda: attitude_translation(DOWN,pix,*calib,prior)
            pose = select_down_pose(DOWN,pix,*calib,result,fallback=fallback,
                                    max_px=DOWN_TAG_MAX_REPROJECTION_PX)
            result = (pose.position,pose.rotation) if pose is not None else None
            if pose is None:
                decision += "_no_qualified_down_pose"
        if result is not None:
            p,r=result
            if down:
                self.down_quality=dict(tag_id=int(h["id"]),family="tag36h11",hamming=int(h["hamming"]),
                    margin=float(h["margin"]),minimum_corner_border_px=float(np.min(np.column_stack(
                    (pix,np.array([1279,799])-pix)))),reprojection_px=pose.reprojection_px,
                    pose_source=pose.source,
                    attitude_match=match.method if match else "legacy_nearest",
                    attitude_bracket_us=match.bracket_us if match else None,corners_px=pix.tolist())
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
        history=self.history.setdefault(key,deque())
        if history and t-history[-1][0]>220_000:
            history.clear()
        history.append((t,p))
        while history and t-history[0][0]>270_000:
            history.popleft()
        v=None
        if len(history)>=3 and t-history[0][0]>=140_000:
            x=np.array([(stamp-t)*1e-6 for stamp,_ in history])
            x-=x.mean()
            v=(x @ np.asarray([pose for _,pose in history]))/float(x@x)
            if np.linalg.norm(v)>2.0:
                v=None
        self.last_output=t,key,p
        with self.lock:
            near = min(self.clock,key=lambda p:abs(p[0]-t),default=None)
        capture_wall_us = near[1]+t-near[0] if near and abs(near[0]-t)<=8000 else None
        data=dict(capture_wall_us=capture_wall_us,exposure_us=t,rx_mono_us=rx,camera=key,frame="hpad_survey_ENU",epoch=self.epoch,
                  xyz=p.tolist(),origin=self.reference.tolist(),velocity=None if v is None else v.tolist(),
                  yaw=math.atan2(r[1,0],r[0,0]))
        if key=="down":
            data.update(self.down_quality)
            if self.nested is not None:
                # Stamp the completed solve, independent of camera receipt.
                data["published_mono_us"]=time.monotonic_ns()//1000
        tmp=self.dir/"tag_pose.tmp"
        tmp.write_text(json.dumps(data))
        os.replace(tmp,self.dir/"tag_pose.json")
        if key=="down":
            with (self.dir/"down_tag_quality.jsonl").open("a") as log:
                log.write(json.dumps(data,allow_nan=False)+"\n")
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
    def process_feedback():
        while run and rclpy.ok():
            rclpy.spin_once(l.ros,timeout_sec=.02)
    Thread(target=process_feedback,daemon=True).start()
    while run and rclpy.ok():
        for packet in sorted(l.pop(),key=lambda e:e[1][0]):
            l.handle(*packet)
        time.sleep(.003)
    l.csv.close()
    os._exit(0)

if __name__=="__main__":
    main()
