"""Private SITL adapter; one writer, real feedback, one Start."""
import argparse
from collections import deque
from dataclasses import asdict
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import statistics
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleAttitudeSetpoint, VehicleOdometry
from gz.msgs.actuators_pb2 import Actuators
from gz.msgs.clock_pb2 import Clock as GzClock
from gz.transport import Node as GzNode

from attitude_bootstrap_observe import continuity, span
from attitude_initialization import Attitude, Bootstrap, Handoff, Observations
from bootstrap_reference import rotation
from mission_control import Position
from hpad_frame import HpadFrame, rotate_en_to_ne
from f04_outbound_route import Leg, Route
from f04_board_anchor import atomic_json, load_json
from f04_board_feedback import BoardFeedback
from f04_fusion_edge import FusionEdge
from f04_cruise3 import CruiseRoute, ENTRY_FOOTPRINT, STOP_TOLERANCE_V, STOP_TOLERANCE_XY, STOP_TOLERANCE_Z
from land_feedback import ground_stationary
from offboard_lease import AuthorityFeedback, NAV_OFFBOARD, OffboardLease
from pressure_height import pressure_height_m
from sitl_f04_control import ARMED, ARM_DISARM, Control, DISARMED, stamp, wire

HERE=Path(__file__).resolve().parent
EV=wire("/fmu/in/vehicle_visual_odometry",VehicleOdometry)
NAN=math.nan


def angle(a,b):
    return math.remainder(a-b,math.tau)


def quat(r,p,y):
    cr,cp,cy=(math.cos(a/2) for a in (r,p,y))
    sr,sp,sy=(math.sin(a/2) for a in (r,p,y))
    return (cr*cp*cy+sr*sp*sy,sr*cp*cy-cr*sp*sy,cr*sp*cy+sr*cp*sy,cr*cp*sy-sr*sp*cy)


def ne(enu,delta):
    return rotate_en_to_ne(enu[0],enu[1],delta)


def xyz(p):
    return (float(p.x),float(p.y),float(p.z))


def vel(p):
    return (float(p.vx),float(p.vy),float(p.vz))


def resets(p):
    return (p.xy_reset_counter,p.z_reset_counter,p.heading_reset_counter,p.vxy_reset_counter,p.vz_reset_counter)


def robust(stamped):
    stamped=tuple(stamped)
    if not stamped:
        return None
    pairs=[(a,b) for j,a in enumerate(stamped) for b in stamped[j+1:] if 80_000<=b[0]-a[0]<=250_000]
    if len(pairs)<3:
        return None
    v=tuple(statistics.median((b[1][i]-a[1][i])*1e6/(b[0]-a[0]) for a,b in pairs) for i in (0,1))
    t0=stamped[-1][0]
    p=tuple(statistics.median(row[1][i]+v[i]*(t0-row[0])*1e-6
                              for row in stamped if t0-row[0]<=90_000) for i in (0,1))
    return p,v


def gate(d,op):
    base=d.parent
    proofs={key:base/run/name for key,run,name in (
        ("pressure","direct_f04_pressure_01","pressure_fixture.json"),
        ("geometry","direct_f04_geometry_01","clearance.json"),
        ("disarmed",os.getenv("RM27_DRY_PROOF","direct_f04_candidate_02"),"flight_audit.json"))}
    data={k:json.loads(p.read_text()) for k,p in proofs.items()}
    if not (data["pressure"]["passed"] and data["geometry"]["passed"] and data["disarmed"]["verdict"]=="PASS"):
        raise ValueError("flight dependencies are not verified")
    if (proofs["disarmed"].parent/"vio_build.sha256").read_bytes()!=(d/"vio_build.sha256").read_bytes():
        raise ValueError("disarmed transport proof does not match the selected VIO/stereo build")
    for name,expected in data["geometry"]["sha256"].items():
        with open(name,"rb") as f:
            if hashlib.file_digest(f,"sha256").hexdigest()!=expected:
                raise ValueError("geometry resource changed: "+name)
    if op in ("outbound","stage1") and not any(json.loads(p.read_text()).get("verdict")=="PASS"
                                for p in base.glob("direct_f04_short_*/flight_audit.json")):
        raise ValueError("powered short flight has not passed")
    (d/"verified_dependencies.json").write_text(json.dumps({k:str(p) for k,p in proofs.items()},indent=2)+"\n")
    return json.loads((HERE/"f04_acceptance.json").read_text())


class Flight(Control):
    def __init__(self,d,op):
        self.cfg=gate(d,op)
        plan=os.environ.get("RM27_OUTBOUND_PLAN")
        if plan and op!="outbound":
            raise ValueError("the diagonal plan is only for outbound")
        self.cruise3=op=="stage1"
        self.route=CruiseRoute.read(directory=d,snapshot=True) if self.cruise3 else (Route.read(plan,d) if plan else None)
        if self.cruise3 and not (d/"stage1_prelaunch.json").is_file():
            raise ValueError("stage one requires frozen prelaunch evidence")
        self.fusion_edge=FusionEdge()
        self.fusion_ready=False
        self.board=BoardFeedback()
        self.board_good=False
        self.board_enabled=False
        self.board_last_valid=None
        self.board_prior_at=0.
        self.terminal_clear=False
        self.terminal_released=False
        self.active_leg=None
        self.route_speed=0.
        super().__init__(d)
        self.op=op
        self.excitation=os.environ.get("RM27_EXCITATION","baseline")
        if self.excitation not in ("baseline","historic","right","right_low"):
            raise ValueError("unknown excitation profile")
        self.feedback=(d/"feedback.jsonl").open("w",buffering=1)
        self.targets=(d/"setpoints.jsonl").open("w",buffering=1)
        if self.cruise3:
            self.create_subscription(VehicleOdometry,EV,self.recv_vision_timed,qos_profile_sensor_data)
        else:
            self.create_subscription(VehicleOdometry,EV,lambda m:self.recv("vision",m),qos_profile_sensor_data)
        self.setter["trajectory_setpoint"]=self.create_publisher(
            TrajectorySetpoint,wire("/fmu/in/trajectory_setpoint",TrajectorySetpoint),5)
        self.sim_receipt={}
        self.raw_imu=deque(maxlen=32)
        imu_topic=json.loads((d/"bridge_topics.json").read_text())["imu"]
        self.create_subscription(Imu,imu_topic,self.recv_imu,qos_profile_sensor_data)
        self.motor=None
        self.native_clock=deque(maxlen=650)
        self.origin_samples=deque(maxlen=72)
        self.origin_key=None
        self.origin_last_ev=0
        self.hpad_frame=None
        self.origin_locked_at=None
        self.gz=GzNode()
        self.gz_topics=("/world/rm27_world/clock","/Drone-Harrier/command/motor_speed")
        if not self.gz.subscribe(GzClock,self.gz_topics[0],self.recv_native_clock):
            raise RuntimeError("Gazebo exposure clock unavailable")
        if not self.gz.subscribe(Actuators,self.gz_topics[1],self.recv_motors):
            raise RuntimeError("motor output observer unavailable")
        self.boot=self.fault=self.mat_epoch=self.pos_epoch=self.first_position=None
        self.arm_seen=self.air_seen=False
        self.track_epoch=0
        self.track=deque(maxlen=12)
        self.pressure_rx=None
        self.pressure_us=self.cursor=0
        self.pressure_gap=False
        self.goal=self.dwell=self.zero_since=None
        self.enter=time.monotonic()
        self.entry_sim=0.
        self.legs=[]
        self.leg=0

    def record(self,f,event,**row):
        f.write(json.dumps(dict(event=event,phase=self.phase,sim_s=self.clock[0] if self.clock else None,
                                mono_s=time.monotonic(),wall_us=stamp(),**row))+"\n")

    def move(self,phase,**data):
        super().move(phase,**data)
        self.enter=time.monotonic()
        self.entry_sim=self.clock[0] if self.clock else 0.
        self.dwell=None
        print(phase,data,flush=True)

    def recv_native_clock(self,m):
        t=m.sim.sec*1_000_000+m.sim.nsec//1000
        wall=m.system.sec*1_000_000+m.system.nsec//1000
        if t>0 and wall>0:
            self.native_clock.append((t,wall))

    def recv_motors(self,m):
        v=tuple(float(x) for x in m.velocity)
        if len(v)==4 and all(math.isfinite(x) and x>=0 for x in v):
            self.motor=(time.monotonic(),v)

    def zero(self,now):
        m=self.motor
        return bool(m and now-m[0]<.25 and max(m[1])<=.001)

    def recv_vision_timed(self,m,info):
        self.recv("vision",m,info)

    def recv(self,key,m,info=None):
        prior=self.samples.get(key)
        super().recv(key,m)
        if prior is self.samples.get(key):
            return
        if self.clock:
            self.sim_receipt[key]=self.clock[0]
        row=None
        if key=="local_position":
            row=dict(ned=xyz(m),velocity=vel(m),heading=m.heading,epoch=resets(m),
                     valid=[m.xy_valid,m.z_valid,m.v_xy_valid,m.v_z_valid,m.heading_good_for_control],
                     sample_us=m.timestamp_sample)
        elif key=="attitude":
            row=dict(q=[float(x) for x in m.q],epoch=m.quat_reset_counter,sample_us=m.timestamp_sample)
        elif key=="estimator_status_flags":
            row=dict(fusion=[m.cs_ev_pos,m.cs_ev_vel,m.cs_ev_hgt],sample_us=m.timestamp_sample)
        elif key=="vision":
            row=dict(ned=[float(x) for x in m.position],velocity=[float(x) for x in m.velocity],epoch=m.reset_counter,sample_us=m.timestamp_sample)
        if row is not None:
            if info is not None:
                row.update(publish_wall_ns=info["source_timestamp"],dds_rx_wall_ns=info["received_timestamp"])
            self.record(self.feedback,key,source_us=m.timestamp,**row)

    def recv_health(self,m):
        old=self.health
        super().recv_health(m)
        if old is not self.health:
            self.record(self.feedback,"vio",health=self.health[0])

    def recv_state(self,m):
        super().recv_state(m)
        if m.data!=2:
            self.track_epoch+=1

    def recv_imu(self,m):
        t=m.header.stamp.sec*1_000_000+m.header.stamp.nanosec//1000
        a=m.linear_acceleration
        values=(float(a.x),float(a.y),float(a.z))
        if t>0 and (not self.raw_imu or t>self.raw_imu[-1][0]) and all(map(math.isfinite,values)):
            self.raw_imu.append((t,time.monotonic(),values))

    def vertical_accel(self,now,sim,r):
        q=self.raw_imu
        if not q or not -.03<=sim-q[-1][0]/1e6<=.12 or now-q[-1][1]>.15:
            return None
        fresh=[b for t,_,b in q if q[-1][0]-t<=24_000]
        if len(fresh)<3:
            return None
        x,y,z=(statistics.median(v[i] for v in fresh) for i in range(3))
        return float(-r[2,0]*x+r[2,1]*y+r[2,2]*z-9.8)

    def recv_pressure(self,m):
        super().recv_pressure(m)
        if self.pressures and self.pressures[-1][0]>self.pressure_us:
            t=self.pressures[-1][0]
            if self.pressure_us and t-self.pressure_us>140_000 and self.boot:
                self.pressure_gap=True
            self.pressure_us=t
            self.pressure_rx=time.monotonic()

    def command_params(self,action):
        return {"ARM":(ARM_DISARM,1.,0.),"DISARM":(ARM_DISARM,0.,0.)}.get(action)

    def send(self,action,s):
        if action=="ARM" and not (self.phase=="ACQUIRE" and s.arming_state==DISARMED
                and s.pre_flight_checks_pass and self.lease.stage=="OWNED" and self.start_count==1):
            raise RuntimeError("ARM without confirmed authority")
        if action=="DISARM":
            l=self.current_land(time.monotonic())
            if self.phase!="LAND" or not (l and l.contact and l.landed and not l.freefall):
                raise RuntimeError("DISARM without confirmed contact")
        super().send(action,s)

    def attitude(self,target):
        ts=stamp()
        m=VehicleAttitudeSetpoint(timestamp=ts,q_d=quat(target.roll,target.pitch,target.yaw),
                                  thrust_body=[0.,0.,-target.thrust])
        self.setter["vehicle_attitude_setpoint"].publish(m)
        self.setter["offboard_control_mode"].publish(OffboardControlMode(timestamp=ts,attitude=True))
        self.record(self.targets,"attitude",**asdict(target),motion_target=self.boot.target,right_target_m=self.boot.right_target)

    def position(self,target,landing=False,feedforward=None):
        if not target.valid():
            raise ValueError("invalid trajectory target")
        ts=stamp()
        pt=list(target.ned)
        v=[NAN]*3 if feedforward is None else list(feedforward)
        if landing:
            pt[2]=NAN
            v[2]=self.cfg["landing_speed_m_s"]
        m=TrajectorySetpoint(timestamp=ts,position=pt,velocity=v,acceleration=[NAN]*3,
                             jerk=[NAN]*3,yaw=target.yaw,yawspeed=NAN)
        self.setter["trajectory_setpoint"].publish(m)
        self.setter["offboard_control_mode"].publish(OffboardControlMode(timestamp=ts,position=True))
        self.record(self.targets,"position",ned=[None if math.isnan(x) else x for x in pt],
                    landing=landing,yaw=target.yaw,down_velocity=v[2] if landing else None, feedforward=feedforward)

    def fc_state(self,name,now):
        msg=self.recent(name,now,2.2)
        t=self.sim_receipt.get(name)
        if msg and self.clock and t is not None and 0<=self.clock[0]-t<=.68:
            return msg
        return None

    def attitude_control(self,now):
        m=self.fc_state("control_mode",now)
        return (m and m.flag_control_offboard_enabled and m.flag_control_attitude_enabled
                and not any((m.flag_multicopter_position_control_enabled,m.flag_control_position_enabled,
                             m.flag_control_velocity_enabled,m.flag_control_acceleration_enabled,
                             m.flag_control_altitude_enabled,m.flag_control_climb_rate_enabled,
                             m.flag_control_termination_enabled,m.flag_control_manual_enabled)))

    def publisher_identity(self):
        paths={"/rm27/bootstrap/stereo_pose":"rm27_bootstrap_stereo",
               "/rm27/bootstrap/tracking_state":"rm27_bootstrap_stereo",
               EV:"orb_slam3_px4_bridge","/vio/navigation_health":"orb_slam3_px4_bridge"}
        for topic,owner in paths.items():
            pub=self.get_publishers_info_by_topic(topic)
            if len(pub)!=1 or pub[0].node_name!=owner:
                return False
        pressure=json.loads((self.directory/"bridge_topics.json").read_text())["pressure"]
        return self.count_publishers(pressure)==1

    def init_ready(self,now):
        rows=continuity(self.pairs[-90:])
        if not (rows and rows[-1]["stereo_epoch"] and rows[-1]["stereo_epoch"]==self.stereo_source_epoch
                and self.zero(now) and self.publisher_identity()):
            return False
        p=self.recent("local_position",now,.20)
        if not p or not p.z_valid or not all(map(math.isfinite,xyz(p))):
            return False
        r=rows[-1]
        raw=[v for t,v in self.pressures if r["sim_us"]-3_000_000<=t<=r["sim_us"]]
        if len(raw)<95 or not super().init_ready(now):
            return False
        self.p0=statistics.median(raw)
        self.pad=tuple(r["tag"][:2])
        self.yaw=r["px4_yaw_ned"]
        self.delta=angle(self.yaw,math.pi/2-r["tag_yaw_enu"])
        if abs(self.delta)>.16 or math.dist(self.pad,(13.116631,7.032968))>.055:
            return False
        self.px0=xyz(p)
        self.anchor=ne(self.pad,self.delta)
        self.epoch=(self.clock[2],r["attitude_epoch"],r["stereo_epoch"],self.track_epoch,self.stereo_bad_order)
        self.emit("flight_reference",px4_ned=self.px0,px4_epoch=resets(p),tag_xy_enu=self.pad,
                  pressure_zero_pa=self.p0,raw_pressure_count=len(raw),yaw_transform=self.delta,
                  yaw_px4=self.yaw,tag_yaw_enu=r["tag_yaw_enu"],epoch=self.epoch,
                  stereo_to_enu=self.alignment.to_enu.tolist(),origin_enu=self.alignment.origin_enu.tolist())
        return True

    def input_stereo(self,now,sim):
        p=self.poses[-1] if self.poses else None
        if not (p and self.tracking and self.tracking[0]==2 and now-self.tracking[1]<.26
                and self.stereo_received and now-self.stereo_received<=.20
                and -.03<=sim-p.sample_us/1e6<=.20):
            return None
        if p.sample_us>self.cursor:
            enu=self.alignment.body_in_enu(p)
            if self.track:
                dt=(p.sample_us-self.track[-1][0])/1e6
                if dt>.20 or math.dist(enu,self.track[-1][2])>.045+1.5*dt:
                    self.track.clear()
                    self.track_epoch+=1
            v=ne(enu,self.delta)
            self.track.append((p.sample_us,v,enu))
            self.cursor=p.sample_us
            self.record(self.feedback,"stereo",exposure_us=p.sample_us,ne=v,enu=enu,
                        camera_xyz=p.camera_xyz,q=p.camera_wxyz,epoch=self.stereo_source_epoch,
                        callback_mono_s=self.stereo_received,exposure_age_s=sim-p.sample_us/1e6,
                        callback_age_s=now-self.stereo_received)
        r=robust(self.track)
        return (*r,self.track[-1][2]) if r else None

    def register_hpad_in_vision(self,ev,epoch):
        # PX4's numeric XY before its first valid horizontal fix is not an
        # absolute reference. Register the already locked survey in the real
        # EV NED frame, once, before position authority. Do not write any
        # second EV input or alter PX4's estimator origin.
        if self.hpad_frame is not None:
            return
        if epoch!=self.origin_key:
            self.origin_samples.clear()
            self.origin_key=epoch
            self.origin_last_ev=0
        sample=int(ev.timestamp_sample)
        if sample<=self.origin_last_ev:
            return
        clocks=self.native_clock.copy()
        c=min(clocks,key=lambda row:abs(row[1]-sample),default=None)
        if c is None or abs(c[1]-sample)>6500 or not self.poses:
            return
        stereo=min(self.poses,key=lambda x:abs(x.sample_us-c[0]))
        if abs(stereo.sample_us-c[0])>38_000:
            return
        enu=self.alignment.body_in_enu(stereo)
        ev_ned=tuple(float(v) for v in ev.position)
        if not all(map(math.isfinite,ev_ned)):
            return
        proposal=HpadFrame.from_observation(
            survey_origin=(*self.pad,self.cfg["hpad_model_ground_z_m"]),
            local_ground_down=self.px0[2],stereo_enu=enu,
            vision_ned=ev_ned,yaw_delta=self.delta,epoch=epoch)
        translation=proposal.ned_origin[:2]
        if self.cruise3:
            translation=(*translation,ev_ned[2]+enu[2]-self.cfg["hpad_model_ground_z_m"])
        self.origin_last_ev=sample
        self.origin_samples.append((c[0],translation))
        self.record(self.feedback,"hpad_registration_sample",ev_wall_us=sample,exposure_us=c[0],
                    stereo_exposure_us=stereo.sample_us,enu=enu,vision_xy=ev_ned[:2],vision_ned=ev_ned,
                    px4_pad_xy=translation,epoch=epoch)
        seq=[a for a in self.origin_samples if c[0]-a[0]<=1_600_000]
        if len(seq)<18 or seq[-1][0]-seq[0][0]<950_000:
            return
        center=tuple(statistics.median(a[1][i] for a in seq) for i in range(len(translation)))
        scatter=max(math.dist(a[1],center) for a in seq)
        shift=math.dist(self.px0[:2],center[:2])
        if scatter>.105 or shift>1.50 or (self.cruise3 and abs(center[2]-self.px0[2])>.28):
            return
        if self.cruise3 and max(abs(a[1][2]-center[2]) for a in seq)>.045:
            return
        ned_origin=center if self.cruise3 else (*center,self.px0[2])
        self.hpad_frame=HpadFrame(proposal.enu_origin,ned_origin,self.delta,epoch)
        self.origin_locked_at=self.clock[0]
        self.emit("hpad_position_frame_registered",px4_ground_before_ev=self.px0,
                  px4_pad_ned=self.hpad_frame.ned_origin,enu_pad=self.hpad_frame.enu_origin,
                  yaw_delta=self.hpad_frame.yaw_delta,shift_xy_m=shift,fit_scatter_m=scatter,
                  pair_count=len(seq),fit_span_s=(seq[-1][0]-seq[0][0])/1e6,epoch=epoch)

    def fusion(self,now,p,s=None):
        h,rx=self.health or ({},0.)
        mature=(0<=now-rx<=.58 and h.get("tracking_valid") is True and h.get("imu_initialized") is True
                and h.get("inertial_ba2") is True and -70_000<=stamp()-h.get("sample_wall_us",0)<=530_000)
        if mature:
            ident=(h["instance_id"],h["map_id"],h["reference_epoch"],h["clock_epoch"],h["reset_counter"])
            if self.mat_epoch is None:
                self.mat_epoch=ident
                self.emit("viba2",identity=ident)
            mature=ident==self.mat_epoch
        f=self.recent("estimator_status_flags",now,2.65)
        flag_t=self.sim_receipt.get("estimator_status_flags")
        if flag_t is None or not self.clock or not 0.<=self.clock[0]-flag_t<=1.28:
            f=None
        ev=self.recent("vision",now,.23)
        ok=bool(mature and p and f and ev and h.get("navigation_ready") is True
                and not h.get("airborne_fault") and -100_000<=stamp()-ev.timestamp_sample<=660_000
                and ev.pose_frame==VehicleOdometry.POSE_FRAME_NED
                and p.xy_valid and p.z_valid and p.v_xy_valid and p.v_z_valid and p.heading_good_for_control
                and all(map(math.isfinite,(*xyz(p),*vel(p),p.heading)))
                and f.cs_ev_pos and f.cs_ev_vel and f.cs_ev_hgt)
        ep=(resets(p),self.mat_epoch,ev.reset_counter) if p and ev else ()
        aligned=False
        ok=ok and (not self.cruise3 or self.fusion_ready)
        if ok and s is not None and self.boot is not None:
            self.register_hpad_in_vision(ev,ep)
            frame=self.hpad_frame
            represented=frame.to_enu(xyz(p),epoch=ep) if frame and frame.epoch==ep else None
            ex=math.dist(represented[:2],s[2][:2]) if represented is not None else None
            ez=abs(self.px0[2]-p.z-self.boot.filtered)
            ez_stereo=abs(represented[2]-s[2][2]) if represented is not None else None
            if self.cruise3 and represented is not None:
                ez=abs(represented[2]-self.cfg["hpad_model_ground_z_m"]-self.boot.filtered)
            evv=math.dist(s[1],vel(p)[:2])
            # Stereo ENU carries NumPy scalars. Keep the adapter boundary in
            # native Python types so recording a qualified alignment cannot
            # interrupt the control loop.
            aligned=bool(represented is not None and self.clock[0]-self.origin_locked_at>.22
                         and ex<=.26 and ez<=.28 and evv<=.26 and abs(angle(p.heading,self.yaw))<=.18
                         and (not self.cruise3 or ez_stereo<=.10))
            self.record(self.feedback,"alignment",xy_error=ex,height_error=ez,stereo_height_error=ez_stereo,velocity_error=evv,
                        stereo_enu=s[2],px4_in_enu=represented,epoch=ep)
        return ok,ep,mature,aligned

    def handoff_guard(self,now):
        if not self.cruise3 or not self.mat_epoch:
            return None
        h=self.health[0] if self.health else {}
        if h.get("airborne_fault") or h.get("requires_disarm"):
            return "vio_airborne_fault:"+str(h.get("fault_reason"))
        p=self.recent("local_position",now,.20)
        f=self.recent("estimator_status_flags",now,2.65)
        flags=bool(f and f.cs_ev_pos and f.cs_ev_vel and f.cs_ev_hgt)
        state=(p.timestamp,p.timestamp_sample,xyz(p),p.heading,resets(p),
               p.xy_valid and p.z_valid and p.v_xy_valid and p.v_z_valid and p.heading_good_for_control
               and all(map(math.isfinite,(*xyz(p),p.heading)))) if p else None
        ready,reason=self.fusion_edge.step(f.timestamp if f else 0,flags,state,
                                        self.hpad_frame.epoch[0] if self.hpad_frame else None)
        if ready and not self.fusion_ready:
            self.emit("fusion_reference_qualified",flag_us=f.timestamp,local_us=p.timestamp,
                      local_sample_us=p.timestamp_sample,px4_epoch=resets(p))
        self.fusion_ready=ready
        return reason

    def observations(self,now,sim,att,land,status):
        p=self.recent("local_position",now,.20)
        s=self.input_stereo(now,sim)
        pa=self.pressures
        if not (s and pa and self.pressure_rx and now-self.pressure_rx<=.20):
            return None
        t,pressure=pa[-1]
        raw=[v for ts,v in pa if 0<=t-ts<=70_000]
        if len(raw)<2 or min(sim-t/1e6,sim-self.cursor/1e6)<-.04:
            return None
        r=rotation(att.q)
        yaw=math.atan2(r[1,0],r[0,0])
        tilt=math.degrees(math.acos(max(-1.,min(1.,r[2,2]))))
        enu=s[2]
        epoch=(self.clock[2],att.quat_reset_counter,self.stereo_source_epoch,self.track_epoch,self.stereo_bad_order)
        clear=(tilt<=self.cfg["max_bank_pitch_deg"] and not self.pressure_gap and
               all(lo<=x<=hi for (lo,hi),x in zip(self.cfg["bootstrap_body_center_xy_enu_m"],enu[:2])))
        air=not (land.contact or land.landed or land.freefall)
        auth=self.lease.stage=="OWNED" and status.nav_state==NAV_OFFBOARD
        imu=self.vertical_accel(now,sim,r)
        if imu is None:
            return None
        ready,ep,mat,aligned=self.fusion(now,p,s)
        ctrl=self.fc_state("control_mode",now)
        pos=bool(ctrl and ctrl.flag_armed and ctrl.flag_control_offboard_enabled
                and ctrl.flag_control_position_enabled and ctrl.flag_multicopter_position_control_enabled
                and self.first_position is not None and ctrl.timestamp>self.first_position)
        obs=Observations(sim,statistics.mean(raw),max(0.,sim-t/1e6),s[0],s[1],max(0.,sim-self.cursor/1e6),
                         now-self.samples["attitude"][1],yaw,epoch,air,auth,clear,mat,ready,aligned,
                         xyz(p) if p else None,p.heading if p else None,ep,pos,vel(p) if p else None,
                         now-self.samples["local_position"][1] if p else math.inf,
                         vertical_acceleration_m_s2=imu,
                         lateral_acceleration_m_s2=9.80665*float(r[2,1]),
                         forward_acceleration_m_s2=9.80665*float(r[2,0]))
        self.record(self.feedback,"bootstrap",**asdict(obs),pressure_raw=pressure,pressure_source_us=t,
                    pressure_filtered=self.boot.filtered if self.boot else None,
                    vertical_velocity=self.boot.velocity if self.boot else None,enu=enu,tilt_deg=tilt,
                    motors=self.motor[1] if self.motor else None)
        return obs

    def to_ned(self,p):
        return self.hpad_frame.to_ned(p,epoch=self.pos_epoch)

    def velocity_enu(self,velocity):
        vn,ve,vd=velocity
        c,s=math.cos(self.delta),math.sin(self.delta)
        return (c*ve-s*vn,s*ve+c*vn,-vd)

    def board_point(self,actual):
        raw=self.hpad_frame.to_enu(actual,epoch=self.pos_epoch)
        return tuple(a+b for a,b in zip(raw,self.board.offset)) if self.board_enabled else raw

    def board_target(self,enu):
        point=tuple(a-b for a,b in zip(enu,self.board.offset)) if self.board_enabled else enu
        return self.to_ned(point)

    def observe_board(self,p,now,sim,dt):
        att=self.recent("attitude",now,.14)
        epoch=[self.pos_epoch[0],self.pos_epoch[1],self.pos_epoch[2]]
        # Normalize nested tuples to the JSON representation used by the observer.
        epoch=json.loads(json.dumps(epoch))
        if att and att.quat_reset_counter==self.epoch[1] and now-self.board_prior_at>=.022:
            self.board_prior_at=now
            reference_clock=self.native_clock.copy()
            match=min(reference_clock,key=lambda row:abs(row[1]-p.timestamp_sample),default=None)
            if match and abs(match[1]-p.timestamp_sample)<=18_000 and 0<=sim-match[0]/1e6<=.12:
                atomic_json(self.directory/"board_prior.json",dict(active=True,sim_us=match[0],mono=now,
                    enu=self.hpad_frame.to_enu(xyz(p),epoch=self.pos_epoch),
                    velocity=self.velocity_enu(vel(p)),q=[float(v) for v in att.q],delta=self.delta,epoch=epoch))
        row=load_json(self.directory/"board_observation.json")
        new=self.board.ingest(row,sim,now,epoch)
        current=self.board.correction(sim)
        if current is not None:
            self.board_last_valid=sim
        self.board_good=bool(current is not None and
                            (self.board.track(current,dt) if self.board_enabled else False))
        if new:
            self.record(self.feedback,"terminal_board_observation",observation=row,correction=current,
                        correction_applied=self.board.offset,qualified=self.board_good)

    def start_optimized_entry(self,actual):
        route=self.route
        origin=self.hpad_frame.to_enu(actual,epoch=self.pos_epoch)
        setpoint=self.hpad_frame.to_enu(self.goal.ned,epoch=self.pos_epoch)
        # This approach stays inside the surveyed H-pad lift footprint.
        footprint=((13.010,13.210),(6.880,7.095),(2.08,2.57))
        if not all(lo<=a<=hi and lo<=b<=hi for (lo,hi),a,b in zip(footprint,origin,setpoint)):
            return "handoff_outside_certified_route_entry"
        if self.cruise3:
            if not all(lo<=a<=hi and lo<=b<=hi for (lo,hi),a,b in zip(ENTRY_FOOTPRINT,origin,setpoint)):
                return "handoff_outside_surveyed_climb_approach"
            self.active_leg=route.entrance(setpoint)
            self.terminal_clear=self.f04_loaded() and route.site_clear(self.directory)
        else:
            self.active_leg=Leg(setpoint,route.entry,.115,.135)
        self.move("ROUTE_ENTRY",actual_enu=origin,entry=route.entry)
        return None

    def step_cruise3(self,actual,velocity,sim,dt):
        route,leg=self.route,self.active_leg
        enu=self.board_point(actual)
        if self.phase=="ROUTE_ENTRY" and not all(lo<=x<=hi for (lo,hi),x in zip(ENTRY_FOOTPRINT,enu)):
            return "outside_surveyed_climb_approach"
        # A continuous transition has to remain in at least one of its two certified sweeps.
        previous=route.legs[self.leg-1] if self.phase=="OUTBOUND" and self.leg in (4,5) else None
        if not leg.contains(enu) and not (previous and previous.contains(enu)):
            self.emit("route_guard",leg=leg.name,actual_enu=enu,deviation=leg.error(enu),
                      tracking_limit=leg.limit,vertical_limit=leg.vertical_limit)
            return "position_tracking_outside_verified_route"
        if sim-self.entry_sim>85.:
            return "route_stage_timeout"
        if self.phase=="TERMINAL_HOLD":
            self.goal=Position(self.board_target(leg.end),self.goal.yaw)
            self.position(self.goal,feedforward=(0.,0.,0.))
            ready=(self.terminal_clear and self.board_good and math.dist(enu,leg.end)<=.045
                   and math.hypot(*velocity)<=.06)
            if self.sustained(sim,ready,.30):
                self.emit("terminal_gate",clear=True,source="f04_static_empty_scene_and_binocular_board",
                          dynamic_avoidance_validated=False,actual_enu=enu,board_offset=self.board.offset)
                self.terminal_released=True
                self.leg+=1
                self.active_leg=route.legs[self.leg]
                self.move("OUTBOUND",terminal_release=True)
            elif sim-self.entry_sim>14.:
                return "terminal_board_reference_or_clearance_unconfirmed"
            return None
        fly_through=leg.name=="descent_start"
        endpoint = None
        if fly_through:
            # Both joins are collinear horizontally. Use a horizontal station
            # crossing, independent of cross-track or height tracking error.
            de,dn=(leg.end[i]-leg.start[i] for i in (0,1))
            beyond=((enu[0]-leg.end[0])*de+(enu[1]-leg.end[1])*dn)/math.hypot(de,dn)
            endpoint = beyond>=0.
        else:
            stopped=(math.dist(enu[:2],leg.end[:2])<=min(STOP_TOLERANCE_XY,leg.limit)
                     and abs(enu[2]-leg.end[2])<=min(STOP_TOLERANCE_Z,leg.vertical_limit)
                     and math.hypot(*velocity)<=STOP_TOLERANCE_V
                     and (not self.board_enabled or self.board_good))
            endpoint = self.sustained(sim,stopped,.18)
        v_enu=self.velocity_enu(velocity)
        motion = leg.track(enu,v_enu,self.route_speed,dt,fly_through=fly_through)
        self.route_speed = motion.speed
        self.record(self.feedback,"route_motion",leg=leg.name,actual_enu=enu,vel_enu=v_enu,
                    passed_endpoint=bool(endpoint),**asdict(motion))
        pt,ff = motion.point,motion.feedforward
        if endpoint and not fly_through:
            pt,ff,self.route_speed=leg.end,(0.,0.,0.),0.
        self.goal=Position(self.board_target(pt),self.goal.yaw)
        self.position(self.goal,feedforward=(*ne(ff,self.delta),-ff[2]))
        if not endpoint:
            return None
        if fly_through:
            # The tracked scalar is in 3D; carry the horizontal component into
            # the next slope without stepping up velocity at the junction.
            following=route.legs[self.leg+1]
            a=math.dist(leg.start[:2],leg.end[:2])/math.dist(leg.start,leg.end)
            b=math.dist(following.start[:2],following.end[:2])/math.dist(following.start,following.end)
            self.route_speed *= a/b
        if self.phase=="ROUTE_ENTRY":
            self.active_leg=route.legs[0]
            self.move("OUTBOUND",waypoints=[item.end for item in route.legs],frame="H-pad ENU")
        elif self.phase=="BOARD_RETREAT":
            self.move("LAND",site="f04_cruise3_retreat_column",enu=leg.end,actual_enu=enu)
        else:
            self.emit("waypoint_reached",index=self.leg,leg=leg.name,actual_enu=enu,
                      enu=leg.end,actual_speed_m_s=math.hypot(*velocity))
            if leg.name=="terminal_gate":
                self.board_enabled=self.terminal_clear
                self.board_last_valid=sim
                self.move("TERMINAL_HOLD",target=leg.end)
                return None
            self.leg+=1
            if self.leg==len(route.legs):
                self.move("BOARD_HOVER",target=self.goal.ned,plate_center_enu=route.plate)
            else:
                self.active_leg=route.legs[self.leg]
                self.dwell=None
        return None

    def step_optimized_route(self,actual,velocity,sim,dt):
        r=self.route
        leg=self.active_leg
        enu=self.hpad_frame.to_enu(actual,epoch=self.pos_epoch)
        speed=math.hypot(*velocity)
        certified_entry=(self.phase!="ROUTE_ENTRY" or
                         all(lo<=a<=hi for (lo,hi),a in zip(
                             ((13.010,13.210),(6.880,7.095),(2.045,2.60)),enu)))
        if not certified_entry or not leg.contains(enu):
            self.emit("route_guard",index=self.leg,actual_enu=enu,deviation=leg.error(enu),
                      tracking_limit=leg.limit,vertical_limit=leg.vertical_limit)
            return "position_tracking_outside_verified_route"
        if sim-self.entry_sim>85.:
            return "route_stage_timeout"
        end=self.to_ned(leg.end)
        target,feedforward,self.route_speed=r.advance(self.goal.ned,end,self.route_speed,dt,
                        slow=self.phase in ("BOARD_RETREAT","ROUTE_ENTRY"))
        self.goal=Position(target,self.goal.yaw)
        self.position(self.goal,feedforward=feedforward)
        if not self.sustained(sim,target==end and math.dist(enu[:2],leg.end[:2])<=.072 and
                              abs(enu[2]-leg.end[2])<=.072 and speed<=.095,.18):
            return None
        if self.phase=="ROUTE_ENTRY":
            self.active_leg=r.legs[0]
            self.move("OUTBOUND",waypoints=[item.end for item in r.legs],frame="H-pad ENU")
        elif self.phase=="BOARD_RETREAT":
            self.move("LAND",site="verified_board_landing_column",enu=r.retreat.end)
        else:
            self.emit("waypoint_reached",index=self.leg,position=actual,target=end,actual_enu=enu)
            self.leg+=1
            if self.leg==len(r.legs):
                self.move("BOARD_HOVER",target=end,plate_center_enu=r.plate)
            else:
                self.active_leg=r.legs[self.leg]
                self.dwell=None
        return None

    def start_route(self):
        x,y=self.pad
        z=self.cfg["exit_height_enu_m"]
        goal=self.cfg["board_hover_enu_m"]
        self.legs=[self.to_ned(p) for p in ((x,y,z),(x+5.,y,z),(x+6.,y+.08,z),(x+6.,y+.08,goal[2]),goal)]
        self.move("OUTBOUND",waypoints=self.legs)

    def sustained(self,sim,condition,duration):
        self.dwell=(sim if self.dwell is None else self.dwell) if condition else None
        return self.dwell is not None and sim-self.dwell>=duration

    def step_position(self,now,sim,dt,status,land,armed):
        p=self.recent("local_position",now,.20)
        healthy,epoch,_,_=self.fusion(now,p)
        ctrl=self.fc_state("control_mode",now)
        if not (healthy and epoch==self.pos_epoch and ctrl and ctrl.flag_control_offboard_enabled
                and ctrl.flag_control_position_enabled and ctrl.flag_multicopter_position_control_enabled):
            return "position_feedback_or_reference_lost"
        cfg=self.cfg
        actual=xyz(p)
        goal=self.goal
        err=math.dist(actual[:2],goal.ned[:2])
        if self.phase!="LAND" and (land.contact or land.landed or not armed):
            return "unplanned_contact_or_disarm"
        observing=self.cruise3 and (self.phase in ("TERMINAL_HOLD","BOARD_HOVER","BOARD_RETREAT")
                                     or (self.phase=="OUTBOUND" and self.leg>=4))
        if observing:
            self.observe_board(p,now,sim,dt)
            if (self.board_enabled and self.phase!="TERMINAL_HOLD"
                    and (self.board_last_valid is None or sim-self.board_last_valid>.38)):
                return "terminal_board_observation_lost"
        if self.cruise3 and self.phase in ("ROUTE_ENTRY","OUTBOUND","TERMINAL_HOLD","BOARD_RETREAT"):
            return self.step_cruise3(actual,vel(p),sim,dt)
        if self.route and self.phase in ("ROUTE_ENTRY","OUTBOUND","BOARD_RETREAT"):
            return self.step_optimized_route(actual,vel(p),sim,dt)
        if self.route and self.phase=="BOARD_HOVER":
            enu=self.board_point(actual) if self.cruise3 else self.hpad_frame.to_enu(actual,epoch=self.pos_epoch)
            dist=math.dist(enu,self.route.plate)
            if not self.route.legs[-1].contains(enu):
                return "board_hover_outside_verified_route"
            if self.cruise3:
                goal=self.goal=Position(self.board_target(self.route.hover),goal.yaw)
            self.position(goal)
            position_error=math.dist(enu,self.route.hover)
            speed=math.hypot(*vel(p))
            if self.cruise3:
                ok=(self.terminal_released and self.board_good and dist<=self.route.distance and position_error<=self.route.position_tol
                    and speed<=self.route.speed_tol and dt<=.10)
                self.record(self.feedback,"hover_window",enu=enu,plate_distance_m=dist,
                            position_error_m=position_error,velocity=vel(p),speed_m_s=speed,eligible=ok)
            else:
                ok=(dist<=self.route.distance-.08 and position_error<=.075 and speed<=.14)
            if self.sustained(sim,ok,self.route.dwell):
                self.emit("hover_confirmed",ned=actual,vel=vel(p),dwell_s=sim-self.dwell,
                          stage=self.phase,enu=enu,plate_distance_m=dist)
                self.active_leg=self.route.retreat
                self.move("BOARD_RETREAT",target=self.route.retreat.end)
            elif sim-self.entry_sim>18.:
                return "board_hover_not_stable"
            return None
        if self.phase in ("HPAD_HOLD","HPAD_CENTER","BOARD_HOVER"):
            self.position(goal)
            tol=cfg["position_horizontal_tolerance_m"] if self.phase=="BOARD_HOVER" else .12
            ok=(err<=tol and abs(p.z-goal.ned[2])<=cfg["position_height_tolerance_m"]
                and math.hypot(*vel(p))<=cfg["position_max_arrival_speed_m_s"])
            if self.sustained(sim,ok,cfg["position_stable_s"]):
                self.emit("hover_confirmed",ned=actual,vel=vel(p),dwell_s=sim-self.dwell,stage=self.phase)
                if self.phase=="HPAD_HOLD" and self.op in ("outbound","stage1"):
                    if self.route:
                        return self.start_optimized_entry(actual)
                    self.start_route()
                elif self.phase=="HPAD_HOLD":
                    self.goal=Position((*self.hpad_frame.ned_origin[:2],goal.ned[2]),goal.yaw)
                    self.move("HPAD_CENTER")
                else:
                    self.move("LAND",site=self.op)
        elif self.phase=="OUTBOUND":
            target=self.legs[self.leg]
            dif=tuple(a-b for a,b in zip(target,goal.ned))
            d=math.hypot(*dif)
            pace=cfg["vertical_speed_m_s"] if abs(dif[2])>.001 else cfg["route_speed_m_s"]
            fac=min(1.,pace*dt/d) if d else 1.
            next_pos=tuple(b+fac*a for a,b in zip(dif,goal.ned))
            if math.dist(actual,next_pos)>.55:
                return "position_tracking_outside_corridor"
            self.goal=Position(next_pos,goal.yaw)
            self.position(self.goal)
            if d<.012 and math.dist(actual,target)<=.17 and math.hypot(*vel(p))<.24:
                self.emit("waypoint_reached",index=self.leg,position=actual,target=target)
                self.leg+=1
                if self.leg==len(self.legs):
                    self.move("BOARD_HOVER",target=target)
        elif self.phase=="LAND":
            ground_enu_z=self.hpad_frame.enu_origin[2] if self.op=="short" else cfg["board_ground_enu_m"]
            down=self.to_ned((*self.pad,self.route.touchdown_z if self.route else ground_enu_z))[2]
            margin=self.route.landing_margin if self.cruise3 else (.108 if self.route else .42)
            if err>margin or (land.contact and abs(p.z-down)>.36) or p.z>down+.45:
                return "contact_or_position_outside_planned_site"
            lm=self.recent("land_detected",now,2.1)
            settled=ground_stationary(land,lm,vel(p))
            if self.sustained(sim,settled,.36) and armed:
                self.emit("planned_landing_contact",ned=actual,velocity=vel(p),dwell_s=sim-self.dwell,
                          land_sample_us=land.source_us,px4_at_rest=lm.at_rest,
                          px4_low_throttle=lm.has_low_throttle)
                self.send("DISARM",status)
                self.move("DISARM")
            elif not armed:
                return "disarmed_before_confirmed_planned_landing"
            elif sim-self.entry_sim>16.:
                return "planned_landing_timeout"
            else:
                self.position(goal,landing=True)
        return None

    def abort(self,reason):
        if self.fault is None:
            self.fault=dict(phase=self.phase,reason=reason,sim_s=self.clock[0] if self.clock else None)
            if self.lease:
                self.lease.revoke(reason)
            self.move("HUMAN_STOP" if reason=="human_stop" else "WITHDRAW",first_failure=self.fault)

    def finish(self,why):
        good=self.phase=="COMPLETE" and self.arm_seen and self.air_seen and self.start_count==1
        result="CONTROLLER_PASS" if good else "FAIL"
        self.emit("finish",reason=why,verdict=result)
        (self.directory/"control_result.json").write_text(json.dumps(dict(
            scope=self.op,phase=self.phase,verdict=result,counts=self.counts,start_count=self.start_count,
            excitation=self.excitation,
            first_failure=self.fault or (None if good else why),armed=self.any_armed,airborne_feedback=self.air_seen
        ),indent=2)+"\n")
        return int(not good)

    def flight(self,executor=None):
        start=time.monotonic()
        last_tick=0.
        prev_sim=None
        streamed=False
        preflight=set()
        while time.monotonic()-start<445.:
            if executor is None:
                rclpy.spin_once(self,timeout_sec=.008)
            else:
                executor.spin_once(timeout_sec=.004)
                if time.monotonic()-last_tick>=.040:
                    drain_until=time.monotonic()+.006
                    for _ in range(24):
                        if time.monotonic()>=drain_until:
                            break
                        executor.spin_once(timeout_sec=0.)
            now=time.monotonic()
            if self.human_stop:
                self.abort("human_stop")
            if now-last_tick<.040:
                continue
            last_tick=now
            c=self.clock
            sim=c[0] if c else 0.
            st=self.fc_state("status",now)
            att=self.recent("attitude",now,.20)
            land=self.current_land(now,route_in_flight=bool(self.route and self.phase in (
                "ROUTE_ENTRY","OUTBOUND","TERMINAL_HOLD","BOARD_HOVER","BOARD_RETREAT")))
            armed=bool(st and st.arming_state==ARMED)
            if self.fault:
                if st and not armed and land and land.landed and self.zero(now):
                    return self.finish("withdrawn_and_ground_confirmed")
                if now-self.enter>25.:
                    return self.finish("px4_protection_exit_unconfirmed")
                continue
            if self.phase=="WAIT_START":
                if self.cruise3:
                    start_input=self.directory/"start.request"
                    requested=start_input.is_file()
                    if requested:
                        if start_input.read_text().strip()!=self.directory.name:
                            self.abort("start_request_does_not_match_run")
                            continue
                        start_input.rename(self.directory/"start.accepted")
                else:
                    requested=self.start_edge.update(now,(now-start>=.6) if c else False)
                if requested:
                    self.start_count+=1
                    self.emit("start",source="one_shot_local_file" if self.cruise3 else "simulated_edge")
                    self.move("PREFLIGHT")
                elif self.cruise3 and now-start>52.:
                    self.abort("no_start_received")
                continue
            ok=bool(st and (st.system_id,st.component_id)==(1,1) and not st.failsafe and not st.gcs_connection_lost
                    and att and land and not land.freefall and c and c[2]==0 and self.unique_writer())
            if self.phase=="PREFLIGHT":
                self.pair()
                if now-self.enter>52.:
                    self.abort("preflight_dependencies_not_current")
                    continue
                if not (ok and not self.any_armed and st.arming_state==DISARMED and st.nav_state!=NAV_OFFBOARD
                        and land.contact and land.landed and self.init_ready(now)):
                    continue
                self.lease=OffboardLease(after_sample_us=att.timestamp-1,reference=self.epoch,status_age_limit=2.21)
                self.move("ACQUIRE",nav=st.nav_state)
            if self.phase=="DISARM":
                if (self.command.result==0 and st and st.timestamp>self.command.status_us and not armed
                        and land and land.landed and land.contact and self.zero(now)):
                    self.zero_since=now if self.zero_since is None else self.zero_since
                    if now-self.zero_since>=.70:
                        self.move("COMPLETE",zero_outputs=self.motor[1])
                        return self.finish("planned_contact_normal_disarm_and_stopped")
                else:
                    self.zero_since=None
                if now-self.enter>4.:
                    self.abort("normal_disarm_or_four_zero_outputs_unconfirmed")
                elif ok and armed:
                    self.position(self.goal,landing=True)
                continue
            if not ok:
                self.emit("guard",status=bool(st),attitude=bool(att),land=bool(land),clock=bool(c),
                          writer=self.unique_writer(),failsafe=st.failsafe if st else None,
                          lost_gcs=st.gcs_connection_lost if st else None)
                self.abort("px4_feedback_lost_failsafe_or_competing_writer")
                continue
            if self.cruise3 and (self.directory/"start.request").exists():
                self.abort("duplicate_start_request")
                continue
            if self.cruise3 and self.phase not in ("ACQUIRE","ARMING","CLIMB","SHIFT_RIGHT","EXCITE"):
                reason=self.handoff_guard(now)
                if reason:
                    self.abort(reason)
                    continue
            if prev_sim is not None and sim<=prev_sim:
                continue
            dt=sim-prev_sim if prev_sim is not None else .04
            prev_sim=sim
            first=self.phase in ("ACQUIRE","ARMING")
            boot=self.phase in ("CLIMB","SHIFT_RIGHT","EXCITE","SETTLE","POSITION_REQUEST")
            obs=self.observations(now,sim,att,land,st) if first or boot else None
            if self.phase=="ACQUIRE" and not streamed and obs is None and now-self.enter<.55:
                continue
            good=(bool(obs and obs.epoch==self.epoch and obs.clearance_ok and obs.stereo_age_s<=.20
                       and obs.pressure_age_s<=.20 and obs.attitude_age_s<=.20) if first or boot else True)
            f=AuthorityFeedback(now,now-self.samples["status"][1],st.nav_state,armed,st.failsafe,
                                obs.epoch if obs else self.epoch,good,int(att.timestamp))
            action=self.lease.update(f,neutral_published=streamed)
            if action=="RELEASE":
                self.emit("guard",observations=bool(obs),clear=obs.clearance_ok if obs else None,
                          stereo_age=sim-self.poses[-1].sample_us/1e6 if self.poses else None,
                          stereo_receipt_age=now-self.stereo_received if self.stereo_received else None,
                          pressure_age=sim-self.pressure_us/1e6 if self.pressure_us else None,
                          imu_age=sim-self.raw_imu[-1][0]/1e6 if self.raw_imu else None,
                          seen_epoch=obs.epoch if obs else None,locked_epoch=self.epoch,dt_sim=dt)
                self.abort(self.lease.reason)
                continue
            if self.phase=="ACQUIRE":
                if armed or not land.contact or not land.landed or not self.zero(now) or now-self.enter>8.:
                    self.abort("prearm_ground_evidence_lost")
                    continue
                self.neutral(quat(0.,0.,self.yaw))
                streamed=True
                if action=="REQUEST_OFFBOARD":
                    self.send("OFFBOARD",st)
                if action in ("ALLOW_ARM_CHECKS","OFFBOARD_OWNED") and self.attitude_control(now):
                    if st.pre_flight_checks_pass and st.timestamp>self.command.status_us:
                        preflight.add(st.timestamp)
                    else:
                        preflight.clear()
                    if len(preflight)>=3:
                        if abs(pressure_height_m(obs.pressure_pa,self.p0))>.20:
                            continue
                        self.boot=Bootstrap(obs,reference_pressure_pa=self.p0,hover_thrust=self.cfg["hover_thrust"],
                                            max_height_m=(self.cfg["front_tag_max_pressure_height_m"] if self.excitation=="right_low"
                                                          else self.cfg["bootstrap_max_pressure_height_m"]),
                                            radius_m=self.cfg["bootstrap_radius_m"],
                                            target_height_m=(self.cfg["front_tag_bootstrap_height_m"] if self.excitation=="right_low"
                                                             else self.cfg["bootstrap_nominal_m"]),
                                            deadline_s=self.cfg["bootstrap_timeout_sim_s"],
                                            forward_excitation_m=self.cfg["bootstrap_forward_excitation_m"],
                                            measured_sitl_dynamics=True,excitation=self.excitation,
                                            right_offset_m=(self.cfg["front_tag_right_offset_m"] if self.excitation=="right_low"
                                                            else self.cfg["bootstrap_right_offset_m"]))
                        self.boot.yaw=self.yaw
                        self.emit("confirmed_preflight",frames=len(preflight),nav=st.nav_state,excitation=self.excitation)
                        self.send("ARM",st)
                        self.move("ARMING")
            elif self.phase=="ARMING":
                if (not st.pre_flight_checks_pass or not land.contact or not land.landed or not self.attitude_control(now)
                        or now-self.enter>3. or self.command.result not in (0,None)):
                    self.abort("arm_rejected_or_arming_feedback_lost")
                    continue
                self.neutral(quat(0.,0.,self.yaw))
                if self.command.result==0 and st.timestamp>self.command.status_us and armed:
                    self.arm_seen=True
                    self.boot.t0=self.boot.last=sim
                    self.move("CLIMB",nav=st.nav_state)
            elif boot:
                if not armed or dt>.18 or (self.phase!="POSITION_REQUEST" and not self.attitude_control(now)):
                    self.abort("lost_attitude_control_or_clock_or_armed_feedback")
                    continue
                if obs.airborne and not self.air_seen and self.boot.filtered>=.23 and self.motor and max(self.motor[1])>650:
                    self.air_seen=True
                    self.emit("airborne_feedback",filtered_pressure_height=self.boot.filtered,motor=self.motor[1])
                if self.air_seen and not obs.airborne:
                    self.abort("unplanned_ground_contact")
                    continue
                target=self.boot.update(obs)
                if isinstance(target,Attitude):
                    if self.phase!=self.boot.phase:
                        self.move(self.boot.phase)
                    self.attitude(target)
                elif isinstance(target,Handoff):
                    if self.phase!="POSITION_REQUEST":
                        self.goal=Position(target.ned,target.yaw)
                        self.first_position=stamp()
                        self.move("POSITION_REQUEST",position=target.ned,yaw=target.yaw)
                    elif self.boot.phase=="POSITION":
                        self.pos_epoch=obs.horizontal_reset
                        self.move("HPAD_HOLD",position=target.ned,yaw=target.yaw,epoch=self.pos_epoch)
                    self.position(self.goal)
                else:
                    self.abort(self.boot.reason)
            else:
                reason=self.step_position(now,sim,dt,st,land,armed) if dt<=.20 else "position_clock_gap"
                if reason:
                    self.abort(reason)
        return self.finish("flight_watchdog_timeout")


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("directory",type=Path)
    p.add_argument("operation",choices=("short","outbound","stage1"))
    a=p.parse_args()
    if (os.environ.get("ROS_DOMAIN_ID")!="63" or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE")!="LOCALHOST"
            or os.environ.get("GZ_PARTITION")!="rm27_mission_preflight_"+a.directory.name):
        p.error("private per-run launcher required")
    if a.operation=="stage1" and os.getenv("RM27_F04_STAGE1")!="1":
        p.error("stage-one flight requires the isolated launcher")
    rclpy.init()
    n=Flight(a.directory,a.operation)
    executor=SingleThreadedExecutor() if n.cruise3 else None
    if executor is not None:
        executor.add_node(n)
    signal.signal(signal.SIGUSR1,lambda *_:setattr(n,"human_stop",True))
    (a.directory/"flight_pid.txt").write_text(f"{os.getpid()}\n")
    try:
        return n.flight(executor)
    except Exception as e:
        n.abort(type(e).__name__+": "+str(e))
        import traceback
        traceback.print_exc()
        end=time.monotonic()+25.
        while n.any_armed and time.monotonic()<end:
            if executor is None:
                rclpy.spin_once(n,timeout_sec=.05)
            else:
                executor.spin_once(timeout_sec=.05)
            s=n.recent("status",time.monotonic(),1.18)
            if s and s.arming_state==DISARMED and n.zero(time.monotonic()):
                break
        return n.finish("adapter_exception")
    finally:
        if executor is not None:
            executor.remove_node(n)
            executor.shutdown()
            for topic in n.gz_topics:
                n.gz.unsubscribe(topic)
            n.gz=None
        for f in (n.events,n.pressure_log,n.feedback,n.targets,n.stereo_delivery):
            if f is not None:
                f.close()
        n.destroy_node()
        rclpy.shutdown()


if __name__=="__main__":
    raise SystemExit(main())
