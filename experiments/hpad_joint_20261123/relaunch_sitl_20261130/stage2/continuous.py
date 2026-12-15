"""One f04 controller and one VIO instance from H-pad departure through return."""
from collections import deque
import json
import math
import os
from pathlib import Path
import statistics
import sys
import time

CAND = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(CAND))
import sitl_f04_flight as f04
from f04_cruise3 import CruiseLeg, digest
from f04_fusion_edge import FusionEdge
from continuous_bootstrap_yaw import CENTER_Z_M, DURATION_S as YAW_SWEEP_S, MIN_START_Z_M, heading_ready, sweep_angle
from continuous_ground_reference import BoardAnchor, compatible_reset, matches_anchor
from land_feedback import ground_stationary
from mission_control import Position
from offboard_lease import AuthorityFeedback, NAV_OFFBOARD, OffboardLease
from pressure_height import pressure_height_m
from return_3m import heading_to_pad
from acceptance import DOWN_TAG_MAX_REPROJECTION_PX, TagSample, TerminalGate
from continuous_height import measure
from continuous_window import GroundWindow
from continuous_tag_descent import DescentWatch
from continuous_flare_height import CheckoutSample, PadHeightAnchor, check_height, DISAGREEMENT_S
from continuous_contact_wait import ContactWait, SETTLED_DWELL_S
from continuous_profile import LANDING_ONLY, NESTED_TARGET
from continuous_turn_recovery import TurnObservation, TurnRecovery, TurnSpace
from continuous_nested_timing import fresh_nested_pose
from continuous_corridor import CorridorRecovery, RECOVERY_MARGIN_M, within
from continuous_tag_guide import FrontGuide, REAR_IDENTITY, FRONT_MAX_AGE_US, STATIONARY_WAIT_S, touchdown_setpoint
from continuous_feedback import Feedback, ReturnPositionHold, decide, PAIR_SLACK_S, EV_FRAME_LIMIT_US
from continuous_vio_guard import GUARD_NODE, RAW_BASE, STATUS_TOPIC
from continuous_tof_observe import TOPIC as TOF_TOPIC, center_range
from continuous_tof_height import (HeightAid, SurfaceAnchor, climb_setpoint, landing_step,
                                   project, sim_time_at_wall, SITL_PAD_CONTACT_M)
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from dataclasses import replace
from continuous_route40_speed import route40_speed
from continuous_all_routes import (outbound, inbound, can_join, carry_horizontal,
                                  climb_ramp, yaw_cap, OUT_PASS, YAW_BASE)

PAD = (13.116631,7.032968,1.9558063)

BOARD = ((24.39,24.65),(7.88,8.18),(.29,.40))

def tilt(q):
    _,x,y,_ = q
    n=math.hypot(*q)
    return math.degrees(math.acos(max(-1.,min(1.,1-2*(x*x+y*y)/(n*n))))) if .98<=n<=1.02 else math.inf

def clamp(x,a,b):
    return min(b,max(a,x))

def return_legs(survey):
    for name in ("leave_board","climb_corridor","west_cruise","south_corridor","pad_corner","pad_top"):
        if survey["mesh_hits"][name]:
            raise ValueError("uncleared return leg: "+name)
        a,b,w=survey["segments_enu"][name]
        yield CruiseLeg(tuple(a),tuple(b),w[0]-.055,max(.06,w[2]-.055),name,.35,.20,.26,0.,.13)

class LandingStageReady(Exception):
    """Intentional exit from the frozen bootstrap loop for the pad-only profiles."""


class Continuous(f04.Flight):
    def __init__(self,d,op):
        super().__init__(d,op)
        if op!="stage1" or os.environ.get("RM27_CONTINUOUS_BASE")!=str(CAND):
            raise ValueError("continuous f04 requires its private launcher")
        survey=json.loads((d/"return_geometry.json").read_text())
        for filename,sha in survey["source_hashes"].items():
            if digest(filename)!=sha:
                raise ValueError("return geometry resource changed: "+filename)
        for key in ("board_lift_16","board_turn_16","pad_approach"):
            if survey["mesh_hits"][key]:
                raise ValueError("mandatory clearance missing: "+key)
        self.return_path=list(return_legs(survey))
        self.all_routes=os.environ.get("RM27_ALL_ROUTES")=="1"
        self.south_connector=None
        if self.all_routes:
            if (os.environ.get("RM27_CONTINUOUS_PROFILE")!="full_nested_tag"
                    or self.route is None or not self.cruise3):
                raise ValueError("combined route candidate requires the surveyed full_nested_tag cruise")
            new, self.south_connector=outbound(tuple(route40_speed(leg,"outbound") for leg in self.route.legs))
            self.route=replace(self.route,legs=new)
            self.return_path=inbound([route40_speed(leg,"return") for leg in self.return_path])
            plan=json.loads((d/"continuous_all_routes_geometry.json").read_text())
            new_legs=(*new[:3],self.south_connector,new[3],*self.return_path[1:4])
            known={r.name:[list(r.start),list(r.end),r.limit,r.vertical_limit] for r in new_legs}
            if (known!=plan["cases"] or any(plan["mesh_hits"].values())
                    or set(known)!=set(plan["mesh_hits"])
                    or min(plan["terrain_min_gaps_m"].values())<.25
                    or plan["reference_sha256"]!=digest(d/"return_geometry.json")
                    or any(digest(CAND/"stage2"/name)!=sha for name,sha in plan["code_sha256"].items())):
                raise ValueError("combined route outside matching static survey")
        certificate=json.loads((d/"front_handoff_geometry.json").read_text())
        west=next(leg for leg in self.return_path if leg.name=="west_cruise")
        a,b,w=certificate["start_enu"],certificate["end_enu"],certificate["swept_radii_m"]
        if (certificate["reference_sha256"]!=digest(d/"return_geometry.json")
                or certificate["survey_sha256"]!=digest(CAND/"stage2/continuous_front_clearance.py")
                or certificate["mesh_hits"]!=[] or certificate["segment"]!=west.name
                or len(a)!=3 or west.error(a)[0]>.001 or west.error(a)[1]>.001
                or tuple(b)!=west.end or tuple(w)!=(.36,.36,.23)):
            raise ValueError("front handoff clearance certificate does not match the return survey")
        # Preserve six centimeters of clearance even when the Tag-derived
        # position is outside the original route preference.
        self.front_envelope=replace(west,start=tuple(a),limit=w[0]-.06,vertical_limit=w[2]-.06)
        self.turn_height=survey["segments_enu"]["board_turn_16"][0][2]
        self.continuing=False
        self.profile=os.getenv("RM27_CONTINUOUS_PROFILE","full")
        self.landing_only=self.profile in LANDING_ONLY
        self.nested_target=self.profile in NESTED_TARGET
        self.vio_guarded=os.getenv("RM27_VIO_CONTINUITY_GUARD")=="1"
        self.vio_guard_status=None
        self.board_stop_anchor=None
        self.tof_enabled=os.getenv("RM27_TOF_AID")=="1"
        self.tof_sample=None
        if self.tof_enabled:
            from gz.msgs.laserscan_pb2 import LaserScan
            if not self.gz.subscribe(LaserScan,TOF_TOPIC,self.receive_tof):
                raise RuntimeError("SITL ToF subscriber unavailable")
            self.gz_topics=(*self.gz_topics,TOF_TOPIC)
        if self.vio_guarded==self.landing_only:
            raise ValueError("continuous VIO input routing does not match mission profile")
        if self.vio_guarded:
            self.create_subscription(String,STATUS_TOPIC,self.record_vio_guard,qos_profile_sensor_data)
        if not self.landing_only:
            turn_survey=json.loads((d/"continuous_turn_geometry.json").read_text())
            low,high=(tuple(turn_survey[key]) for key in ("center_low_enu","center_high_enu"))
            max_tilt=float(turn_survey["max_tilt_deg"])
            surveyed_center=survey["segments_enu"]["board_turn_16"][0]
            if (turn_survey["reference_sha256"]!=digest(d/"return_geometry.json")
                    or turn_survey["survey_sha256"]!=digest(CAND/"stage2/continuous_turn_clearance.py")
                    or turn_survey["mesh_hits"] or not turn_survey["geometry_checked"]
                    or not (len(low)==len(high)==3 and 0.<max_tilt<=20.)
                    or not all(math.isfinite(a) and math.isfinite(b) and a<c<b
                               for a,b,c in zip(low,high,surveyed_center,strict=True))
                    or any(digest(Path(name))!=sha for name,sha in turn_survey["assets_sha256"].items())):
                raise ValueError("board-turn collision survey did not validate")
            self.turn_bounds=(low,high,max_tilt)
        self.cont_exec=None
        if self.landing_only:
            high,low,w=survey["segments_enu"]["pad_approach"]
            # The staging column is a subset of the existing verified swept shaft.
            if (math.dist(high[:2],PAD[:2])>.001 or math.dist(low[:2],PAD[:2])>.001
                    or low[2]>PAD[2]+.18 or high[2]<PAD[2]+1.
                    or w[0]<.125 or w[2]<.14):
                raise ValueError("single-tag staging is outside the verified H-pad shaft")
        self.tag_window=None
        self.final_tag=None
        self.gyro=deque(maxlen=80)
        self.lift_stereo_zero=None
        self.height_disagreed_at=None
        self.completed=[]
        self.feedback_wait=None
        self.feedback_hold=None
        self.nested_diag_at=None
        self.bootstrap_yaw_enabled=os.getenv("RM27_VIBA2_EXCITATION")=="1"
        self.bootstrap_yaw_start=None
        self.bootstrap_yaw_done=False

    def attitude(self,target):
        if self.bootstrap_yaw_enabled and self.bootstrap_yaw_start is not None:
            elapsed=self.clock[0]-self.bootstrap_yaw_start
            target=replace(target,yaw=math.remainder(target.yaw+sweep_angle(elapsed),math.tau))
        return super().attitude(target)

    def flight(self,executor=None):
        self.cont_exec=executor
        try:
            return super().flight(executor)
        except LandingStageReady:
            return self.continue_flight(landing_only=True)

    def start_optimized_entry(self,actual):
        if not self.landing_only:
            return super().start_optimized_entry(actual)
        self.continuing=True
        self.emit("single_tag_baseline",profile=self.profile,tag_id=0,target_above_contact_m=.90,yaw_enu=0.,
                  enu=self.hpad_frame.to_enu(actual,epoch=self.pos_epoch))
        self.move("SINGLE_TAG_STAGE")
        raise LandingStageReady

    def finish(self,why):
        if self.phase=="COMPLETE" and not self.continuing:
            self.continuing=True
            self.completed.append("board_landed_disarmed_zero")
            self.emit("stage1_complete_same_process",reason=why)
            return self.continue_flight()
        return super().finish(why)

    def report(self,reason):
        good=self.phase=="COMPLETE" and "hpad_normal_disarm_zero" in self.completed
        self.emit("continuous_finish",reason=reason,completed=self.completed)
        (self.directory/"continuous_result.json").write_text(json.dumps(dict(
            verdict="CONTROLLER_PASS" if good else "FAIL",start_count=self.start_count,
            phase=self.phase,first_failure=self.fault or (None if good else reason),
            same_map_identity=self.mat_epoch,completed=self.completed,final_tag=self.final_tag),indent=2)+"\n")
        return super().finish(reason)

    def send(self,action,st):
        anchor=None
        if action=="DISARM" and self.phase=="LAND" and not self.landing_only:
            # Capture at the planned stop command, before ground EKF
            # transients can corrupt the local position. Never use truth.
            now=time.monotonic()
            p=self.recent("local_position",now,.20)
            ev=self.recent("vision",now,.23)
            pa=self.pressure(self.clock[0])
            vote,_,ep,_,_=self.locked_feedback(now,p)
            if (vote=="GO" and ep==self.pos_epoch and p is not None and ev is not None and pa is not None
                    and math.dist(f04.xyz(p),ev.position)<=.09
                    and math.hypot(*f04.vel(p))<=.08 and math.hypot(*ev.velocity)<=.08
                    and math.isfinite(p.heading)):
                anchor=BoardAnchor(tuple(float(x) for x in ev.position),float(p.heading),float(pa),ep)
        result=super().send(action,st)
        if anchor is not None:
            self.board_stop_anchor=anchor
            self.emit("board_stop_visual_anchor",ned=anchor.position,heading=anchor.heading,
                      pressure_pa=anchor.pressure_pa,epoch=anchor.epoch,exposure_us=int(ev.timestamp_sample))
        return result

    def receive_tof(self,message):
        t=message.header.stamp
        stamp=int(t.sec)*1_000_000+t.nsec//1000
        if self.tof_sample is None or stamp>self.tof_sample[0]:
            self.tof_sample=(stamp,time.monotonic(),center_range(message),message.range_min,message.range_max)

    def tof_ray(self,sim,now,p,att):
        sample=self.tof_sample
        if not (self.tof_enabled and sample and 0<=now-sample[1]<=.18 and self.native_clock):
            return None
        exposure,_,distance,lower,upper=sample
        clocks=self.native_clock.copy()
        local_sim=sim_time_at_wall(clocks,int(p.timestamp_sample))
        attitude_sim=sim_time_at_wall(clocks,int(att.timestamp_sample))
        if local_sim is None or attitude_sim is None or abs(exposure-local_sim)>60_000:
            return None
        time_shift=(exposure-local_sim)/1e6
        velocity=f04.vel(p)
        ray=project(stamp=exposure,now_us=round(sim*1e6),attitude_sim_us=attitude_sim,q=tuple(att.q),
                    ned=tuple(x+time_shift*v for x,v in zip(f04.xyz(p),velocity,strict=True)),
                    distance=distance,lower=lower,upper=upper)
        # Bring the inferred height back to the local position sample time.
        shift_m=time_shift*velocity[2]
        return replace(ray,height_m=ray.height_m+shift_m,sample_shift_m=shift_m) if ray else None

    def tof_on_pad(self,ray,correction):
        if ray is None or correction is None:
            return False
        enu=self.hpad_frame.to_enu(ray.hit_ned,epoch=self.pos_epoch)
        # Inner flat portion of the existing f04 deck; keep an extra
        # boundary around the footprint of the simulated single beam.
        return (abs(enu[0]+correction[0]-PAD[0])<=.15 and
                abs(enu[1]+correction[1]-PAD[1])<=.075)

    def record_vio_guard(self,message):
        try:
            status=json.loads(message.data)
            if (status["action"] in ("PASS","HOLD","LOCKED") and type(status["mono_s"]) is float
                    and 0<=time.monotonic()-status["mono_s"]<=.25
                    and (self.vio_guard_status is None or status["mono_s"]>self.vio_guard_status["mono_s"])):
                self.vio_guard_status=status
        except (ValueError,KeyError,TypeError):
            pass

    def guard_status(self,now):
        status=self.vio_guard_status
        return status if status and 0<=now-status["mono_s"]<=.25 else None

    def publisher_identity(self):
        if not self.vio_guarded:
            return super().publisher_identity()
        suffix=f04.EV.removeprefix("/fmu/in/vehicle_visual_odometry")
        paths={"/rm27/bootstrap/stereo_pose":"rm27_bootstrap_stereo",
               "/rm27/bootstrap/tracking_state":"rm27_bootstrap_stereo",
               f04.EV:GUARD_NODE,STATUS_TOPIC:GUARD_NODE,
               RAW_BASE+suffix:"orb_slam3_px4_bridge","/vio/navigation_health":"orb_slam3_px4_bridge"}
        for topic,owner in paths.items():
            pub=self.get_publishers_info_by_topic(topic)
            if len(pub)!=1 or pub[0].node_name!=owner:
                return False
        pressure=json.loads((self.directory/"bridge_topics.json").read_text())["pressure"]
        return self.count_publishers(pressure)==1

    def locked_feedback(self,now,p):
        h,hrx=self.health or ({},0.)
        f,frx=self.samples.get("estimator_status_flags",(None,0.))
        ft=self.sim_receipt.get("estimator_status_flags")
        guard=self.guard_status(now)
        waiting=(self.phase=="RETURN_ROUTE" and guard is not None and guard["action"]=="HOLD")
        # A short, explicit quarantine may use the last accepted frame to
        # identify the reference and hold; RETURN_ROUTE still forbids motion.
        ev=self.recent("vision",now,.65 if waiting else .23)
        identity=tuple(h.get(k) for k in ("instance_id","map_id","reference_epoch","clock_epoch","reset_counter"))
        ep=(f04.resets(p),identity,int(ev.reset_counter)) if p is not None and ev is not None else ()
        expected=self.hpad_frame.epoch
        wall=f04.stamp()
        local=bool(p is not None and p.xy_valid and p.z_valid and p.v_xy_valid and p.v_z_valid
                   and p.heading_good_for_control and all(map(math.isfinite,(*f04.xyz(p),*f04.vel(p),p.heading))))
        live_ev=bool(ev is not None and ev.pose_frame==ev.POSE_FRAME_NED
                     and -100_000<=wall-ev.timestamp_sample<=EV_FRAME_LIMIT_US
                     and all(map(math.isfinite,(*ev.position,*ev.velocity))))
        agrees=False
        if live_ev and local:
            # Move EV to the PX4 sample time for comparison only.
            dt=clamp((int(p.timestamp_sample)-ev.timestamp_sample)/1e6,0.,.35)
            predicted=tuple(a+dt*b for a,b in zip(ev.position,ev.velocity,strict=True))
            agrees=math.dist(predicted,f04.xyz(p))<=.24 and math.dist(ev.velocity,f04.vel(p))<=.38
        v=Feedback(tuple(bool(getattr(f,k)) for k in ("cs_ev_pos","cs_ev_vel","cs_ev_hgt")) if f else None,
            now-frx,self.clock[0]-ft if self.clock and ft is not None else math.inf,now-hrx,
            wall-int(h.get("sample_wall_us",0)), all(h.get(k) is True for k in ("tracking_valid","imu_initialized","inertial_ba2")),
            h.get("navigation_ready") is True,bool(h.get("airborne_fault") or h.get("requires_disarm")),
            ep,expected,local,live_ev,agrees)
        action,why=decide(v)
        if self.phase=="RETURN_ROUTE" and guard is not None and guard["action"]=="LOCKED":
            return "STOP","vio_continuity_"+guard["reason"],ep,f,v
        return action,why,ep,f,v

    def handoff_guard(self,now):
        if self.hpad_frame is None or self.pos_epoch is None:
            return super().handoff_guard(now)
        p=self.recent("local_position",now,.20)
        action,why,ep,f,v=self.locked_feedback(now,p)
        if action=="STOP":
            return why
        state=(p.timestamp,p.timestamp_sample,f04.xyz(p),p.heading,f04.resets(p),True)
        ready,reason=self.fusion_edge.step(f.timestamp,True,state,self.pos_epoch[0])
        if reason or not ready:
            return reason or "fusion_reference_unconfirmed"
        self.fusion_ready=True
        return None

    def fusion(self,now,p,s=None):
        if self.hpad_frame is None or self.pos_epoch is None or s is not None:
            return super().fusion(now,p,s)
        action,_,ep,_,_=self.locked_feedback(now,p)
        return action=="GO" and self.fusion_ready,ep,action=="GO",False

    def wait_for_feedback(self,now,p,action):
        if action=="GO":
            if self.feedback_wait is not None:
                self.emit("paired_feedback_resumed",wait_s=now-self.feedback_wait)
            self.feedback_wait=self.feedback_hold=None
            return False
        if action!="HOLD":
            return False
        if self.feedback_wait is None:
            self.feedback_wait=now
            self.feedback_hold=Position(f04.xyz(p),float(p.heading))
            self.emit("paired_feedback_hold",ned=self.feedback_hold.ned)
        if now-self.feedback_wait>PAIR_SLACK_S:
            self.abort("paired_feedback_hold_timeout")
        else:
            self.position(self.feedback_hold)
        return True

    def step_cruise3(self,actual,velocity,sim,dt):
        leg=self.active_leg
        if not (self.all_routes and self.phase=="OUTBOUND" and leg is not None
                and leg.name in ("cruise_top","south_exit","south_connector")):
            return super().step_cruise3(actual,velocity,sim,dt)
        enu=self.board_point(actual)
        if not leg.contains(enu):
            self.emit("route_guard",leg=leg.name,actual_enu=enu,deviation=leg.error(enu),
                      tracking_limit=leg.limit,vertical_limit=leg.vertical_limit)
            return "position_tracking_outside_verified_route"
        if sim-self.entry_sim>85.:
            return "route_stage_timeout"
        following=(self.south_connector if leg.name=="south_exit" else self.route.legs[self.leg+1])
        if following is None:
            raise ValueError("missing join segment")
        speed_cap=.33 if leg.name=="cruise_top" else OUT_PASS+.10
        joined=can_join(leg,following,enu,velocity,speed_cap=speed_cap)
        v=self.velocity_enu(velocity)
        motion=leg.track(enu,v,self.route_speed,dt,fly_through=True)
        self.route_speed=motion.speed
        self.record(self.feedback,"route_motion",leg=leg.name,actual_enu=enu,vel_enu=v,
                    passed_endpoint=joined,**f04.asdict(motion))
        self.goal=Position(self.board_target(motion.point),self.goal.yaw)
        ff=motion.feedforward
        self.position(self.goal,feedforward=(*f04.ne(ff,self.delta),-ff[2]))
        if joined:
            self.emit("waypoint_reached",index=self.leg,leg=leg.name,actual_enu=enu,
                      enu=leg.end,actual_speed_m_s=math.hypot(*velocity))
            self.emit("route_join",direction="outbound",from_leg=leg.name,to_leg=following.name,
                      observed_speed_m_s=math.hypot(*velocity))
            self.route_speed=carry_horizontal(leg,following,self.route_speed)
            self.active_leg=following
            if leg.name!="south_exit":
                self.leg+=1
            self.dwell=None
        return None

    def step_position(self,now,sim,dt,status,land,armed):
        p=self.recent("local_position",now,.20)
        action,why,_,_,_=self.locked_feedback(now,p)
        if (armed and status.nav_state==NAV_OFFBOARD and self.pos_control(now)
                and not land.contact and not land.landed and self.wait_for_feedback(now,p,action)):
            self.dwell=None
            return None
        return super().step_position(now,sim,dt,status,land,armed)

    def observations(self,now,sim,att,land,status):
        obs=super().observations(now,sim,att,land,status)
        if not obs or self.excitation!="right_low":
            return obs
        p=self.poses[-1]
        if self.alignment is None or not self.poses:
            return None
        enu=self.alignment.body_in_enu(p)
        if self.boot is None:
            if land.contact and land.landed and status.arming_state==f04.DISARMED:
                self.lift_stereo_zero=float(enu[2])
            return obs
        if self.lift_stereo_zero is None:
            return None
        h=measure(self.pressures, now=sim, baseline=self.p0,
                  stereo_m=float(enu[2])-self.lift_stereo_zero, ceiling=self.boot.limit_h)
        if h and h.agrees:
            self.height_disagreed_at=None
        elif self.height_disagreed_at is None:
            self.height_disagreed_at=sim
        agree = self.height_disagreed_at is None or sim-self.height_disagreed_at<=.22
        self.record(self.feedback,"launch_height_check",pressure_only_m=h.pressure_only_m if h else None,
                    stereo_m=h.stereo_m if h else None,selected_pa=h.bootstrap_pa if h else None,
                    ceiling_m=self.boot.limit_h,eligible=bool(h and h.safe and agree),
                    sustained_pressure_disagreement=not agree)
        if h is None:
            return None
        clearance=obs.clearance_ok and h.safe and agree
        if self.bootstrap_yaw_enabled:
            z=float(enu[2])
            if (self.bootstrap_yaw_start is None and self.boot.excite_at is not None and obs.airborne
                    and clearance and MIN_START_Z_M<=z<=CENTER_Z_M[1]):
                self.bootstrap_yaw_start=sim
                self.emit("viba2_yaw_sweep_started",enu=enu,yaw_ned=obs.yaw_ned,duration_s=YAW_SWEEP_S)
            if self.bootstrap_yaw_start is not None and not self.bootstrap_yaw_done:
                clearance=clearance and CENTER_Z_M[0]<=z<=CENTER_Z_M[1]
                if clearance and heading_ready(sim-self.bootstrap_yaw_start,obs.yaw_ned,self.boot.yaw):
                    self.bootstrap_yaw_done=True
                    self.emit("viba2_yaw_sweep_centered",enu=enu,yaw_ned=obs.yaw_ned)
            obs=replace(obs,ekf_healthy=obs.ekf_healthy and self.bootstrap_yaw_done)
        return replace(obs,pressure_pa=h.bootstrap_pa,clearance_ok=clearance)

    def recv_imu(self,m):
        super().recv_imu(m)
        q=m.angular_velocity
        t=m.header.stamp.sec*1_000_000+m.header.stamp.nanosec//1000
        if not self.gyro or t>self.gyro[-1][0]:
            self.gyro.append((t,math.hypot(q.x,q.y,q.z)))

    def pos_control(self,now):
        c=self.fc_state("control_mode",now)
        return bool(c and c.flag_control_offboard_enabled and c.flag_control_position_enabled
                    and c.flag_multicopter_position_control_enabled and not c.flag_control_termination_enabled)

    def pressure(self,sim):
        # As with the gyro, a packet may arrive before its matching
        # /clock tick. Validate the newest sample in the selected window.
        window=[(t,p) for t,p in self.pressures if 0<=sim-t/1e6<=.42]
        if len(window)>=10 and 0<=sim-window[-1][0]/1e6<=.15:
            return statistics.median(p for _,p in window)
        return None

    def location(self,p,shift=(0.,0.,0.)):
        return tuple(a+b for a,b in zip(self.hpad_frame.to_enu(f04.xyz(p),epoch=self.pos_epoch),shift,strict=True))

    def front_tag(self,sim,now,att,p):
        r=f04.load_json(self.directory/"return_front_tag.json")
        if not r:
            return None
        try:
            if ((r["camera"],r["frame"],r["family"],r["tag_id"],r["landmark"]) ==
                    ("front","hpad_survey_ENU","tag36h11",1,REAR_IDENTITY)
                    and r["hamming"]==0 and r["margin"]>=35
                    and r["epoch"]==att.quat_reset_counter
                    and type(r["exposure_us"]) is int and 0<=sim*1e6-r["exposure_us"]<=FRONT_MAX_AGE_US
                    and 0<=now-r["rx_mono_us"]/1e6<=.26
                    and len(r["xyz"])==len(r["origin"])==3
                    and len(r["stereo_residual_px"])==2
                    and all(map(math.isfinite,(*r["xyz"],*r["origin"],r["yaw"])))
                    and all(0<=x<=1.1 for x in r["stereo_residual_px"])
                    and abs(f04.angle(self.hpad_frame.yaw_to_ned(r["yaw"],epoch=self.pos_epoch),p.heading))<=.12):
                return r
        except (ValueError,TypeError,KeyError,OverflowError):
            pass
        return None

    def nested_tag_diagnostic(self,sim,now,row,reason):
        if not self.nested_target:
            return
        if self.nested_diag_at is not None and sim-self.nested_diag_at<.25:
            return
        self.nested_diag_at=sim
        rx=row.get("rx_mono_us")
        pub=row.get("published_mono_us")
        stamp=row.get("exposure_us")
        self.record(self.feedback,"nested_tag_input",reason=reason,layer=row.get("tag_layer"),
                    exposure_us=stamp,
                    exposure_age_us=round(sim*1e6)-stamp if type(stamp) is int else None,
                    processing_us=pub-rx if type(pub) is type(rx) is int else None,
                    mailbox_us=round(now*1e6)-pub if type(pub) is int else None)

    def tag(self,sim,now,att,p,correction):
        r=f04.load_json(self.directory/"tag_pose.json")
        if not r or r.get("camera")!="down" or r.get("frame")!="hpad_survey_ENU":
            self.nested_tag_diagnostic(sim,now,r or {},"no_down_pose")
            return None
        try:
            if r.get("velocity") is None:
                self.nested_tag_diagnostic(sim,now,r,"speed_window_not_ready")
                return None
            e,v=tuple(r["xyz"]),tuple(r["velocity"])
            stamp=r["exposure_us"]
            ident=(tuple(r["origin"]),r["epoch"],self.pos_epoch)
            xy_err=math.dist(e[:2],PAD[:2])
            code=(r["family"],r["tag_id"])
            correct_tag=(code==("tag36h11",0) if not self.nested_target
                         else ((code,r.get("tag_layer")) in ((("tag36h11",0),"inner"),(("tagCustom48h12",5),"outer"))))
            # The terminal gate sees one surveyed pad target regardless of
            # which allowed code supplied the nested board measurement.
            nested=self.nested_target
            receipt=r["rx_mono_us"]
            sample_time=r["published_mono_us"] if nested else receipt
            fresh=(fresh_nested_pose(sim_us=round(sim*1e6),now_us=round(now*1e6),
                       exposure_us=stamp,receipt_us=receipt,published_us=sample_time) if nested else
                       0<=sim-stamp/1e6<=.20 and 0<=now-receipt/1e6<=.23)
            if not fresh:
                self.nested_tag_diagnostic(sim,now,r,"pose_time_limit")
                return None
            obj=TagSample("down","tag36h11",0,stamp,sample_time/1e6,
                ident,r["hamming"],r["margin"],r["minimum_corner_border_px"],r["reprojection_px"],
                xy_err,math.hypot(*v[:2]),v[2])
            if not (r["epoch"]==att.quat_reset_counter and len(e)==len(v)==3
                    and all(map(math.isfinite,(*e,*v,r["yaw"])))
                    and len(r["corners_px"])==4 and correct_tag
                    and r["hamming"]==0 and r["margin"]>=35 and r["minimum_corner_border_px"]>=20
                    and 0<=r["reprojection_px"]<=DOWN_TAG_MAX_REPROJECTION_PX
                    and math.dist(e,self.location(p,correction))<=.26
                    and abs(f04.angle(self.hpad_frame.yaw_to_ned(r["yaw"],epoch=self.pos_epoch),p.heading))<=.12):
                self.nested_tag_diagnostic(sim,now,r,"pose_quality_or_reference")
                return None
        except (ValueError,TypeError,KeyError,OverflowError):
            self.nested_tag_diagnostic(sim,now,r,"invalid_pose")
            return None
        self.nested_tag_diagnostic(sim,now,r,"current_pose")
        return obj,e

    def pad_xy(self,actual,tag_enu,max_step=.06):
        # Convert the measured body displacement to NED, not the camera offset.
        error=f04.ne(tuple(a-b for a,b in zip(PAD[:2],tag_enu[:2],strict=True)),self.delta)
        return touchdown_setpoint(actual[:2],(0.,0.),error,max_step=max_step)

    def continue_flight(self,*,landing_only=False):
        t0=time.monotonic()
        last_clock=self.clock[0]
        begin_stamp=f04.stamp()
        pre_board=self.recent("local_position",t0,.20)
        if not landing_only:
            if not pre_board:
                self.abort("no_new_position_at_board_stop")
                return self.report("stopped_before_relaunch")
            self.lease.revoke("board_stop")
            self.lease=None
            self.move("BOARD_RELEASE")
            self.emit("board_stop_retaining_vio",epoch=self.pos_epoch,identity=self.mat_epoch,source_min_us=begin_stamp)
        shift=tuple(self.board.offset)
        ground=pressure0=ground_e=yaw0=turn_yaw=None
        ground_window=GroundWindow()
        reset_window=GroundWindow()
        reset_epoch=None
        reset_edge=FusionEdge()
        next_tick=0.
        next_ground_diagnostic=0.
        leg_n=speed=0
        release_sent=arm_sent=False
        angular_wait=None
        height_anchor=flare_hold=flare_conflict_at=settle_ned=flare_xy=yaw_plan=None
        checkout=deque(maxlen=80)
        board_tof,pad_tof=SurfaceAnchor(),SurfaceAnchor()
        lift_tof_aid,pad_tof_aid=HeightAid(),HeightAid()
        turn_frame=None
        turn_last=None
        turn_corr=(0.,0.,0.)
        turn_recovery=None
        turn_settled=deque(maxlen=30)
        marker=self.directory/"return_turn_height.json"
        descent_watch=tag_hold=tag_pause_us=None
        corridor=CorridorRecovery()
        corridor_hold=corridor_mode=None
        return_position_hold=ReturnPositionHold()
        return_hold_pose=None
        front=FrontGuide()
        front_wait=front_hold=front_evidence=None
        flare_origin=flare_started=flare_tof_corr=None
        contact_wait=ContactWait()
        pad_corr=(0.,0.,0.)
        tag_calibrated=False
        pad_samples=deque(maxlen=14)
        while time.monotonic()-t0<270:
            self.cont_exec.spin_once(timeout_sec=.004)
            poll=time.monotonic()
            if poll<next_tick:
                continue
            next_tick=poll+.04
            for _ in range(18):
                if time.monotonic()-poll>=.006:
                    break
                self.cont_exec.spin_once(timeout_sec=0.)
            # Receipt timestamps are assigned by callbacks during the drain.
            # Freeze the comparison time after callbacks have finished.
            now=time.monotonic()
            c=self.clock
            sim=c[0] if c else last_clock
            st=self.fc_state("status",now)
            ctl=self.fc_state("control_mode",now)
            land=self.current_land(now,route_in_flight=self.phase=="RETURN_ROUTE")
            att=self.recent("attitude",now,.20)
            p=self.recent("local_position",now,.20)
            armed=bool(st and st.arming_state==f04.ARMED)
            if self.human_stop:
                self.abort("human_stop")
            if (self.directory/"start.request").exists():
                self.abort("duplicate_start_request")
            if self.fault:
                if st and st.arming_state==f04.DISARMED and land and land.landed and self.zero(now):
                    return self.report("withdrawn_and_ground_confirmed")
                if now-self.enter>30.:
                    return self.report("withdrawal_not_confirmed")
                continue
            dt=sim-last_clock
            if not c or now-c[1]>.23 or c[2]!=0 or dt<0 or dt>.20:
                self.abort("continuous_clock_lost")
                continue
            if not dt:
                continue
            last_clock=sim
            status_ok=bool(st and (st.system_id,st.component_id)==(1,1) and not st.failsafe
                           and not st.gcs_connection_lost and ctl and att and land and not land.freefall
                           and self.unique_writer())
            # DDS IMU and /clock can arrive in either order. Use only
            # the source samples at or before the selected clock tick.
            angular=[w for t,w in self.gyro if 0<=sim-t/1e6<=.09]
            angular_ok=len(angular)>=5 and math.degrees(max(angular))<=10
            ground_stopped=bool(status_ok and st.arming_state==f04.DISARMED and land.landed and land.contact
                                and self.zero(now) and tilt(att.q)<=15)
            ground_ok=ground_stopped and angular_ok
            if self.phase=="BOARD_RELEASE":
                if now-self.enter>6:
                    self.abort("board_stop_or_offboard_release_unconfirmed")
                elif ground_ok and not release_sent:
                    f04.Control.send(self,"RELEASE",st)
                    release_sent=True
                elif (ground_ok and release_sent and self.command.result==0 and st.timestamp>self.command.status_us
                      and st.nav_state!=NAV_OFFBOARD and not ctl.flag_control_offboard_enabled
                      and ctl.timestamp>self.command.status_us):
                    self.completed.append("old_offboard_released")
                    self.move("RECOVER_SAME_MAP",attitude_deg=tilt(att.q),flip="not_needed")
                continue
            if self.phase=="PAD_DISARM":
                if (st and st.arming_state==f04.DISARMED and self.command.result==0
                        and st.timestamp>self.command.status_us and land and land.landed and land.contact and self.zero(now)):
                    if self.sustained(sim,True,1.25):
                        self.completed.append("hpad_normal_disarm_zero")
                        self.move("COMPLETE",zero_outputs=self.motor[1])
                        return self.report("planned_hpad_contact_normal_disarm_and_stopped")
                else:
                    self.dwell=None
                    if armed and status_ok:
                        self.position(self.goal,landing=True)
                if now-self.enter>5.:
                    self.abort("pad_disarm_or_zero_unconfirmed")
                continue
            if not status_ok or not p:
                if self.phase=="RECOVER_SAME_MAP" and now-self.enter<=18.:
                    continue
                self.abort("status_position_contact_or_writer_lost")
                continue
            action,feedback_reason,ep,fusion_flags,v=self.locked_feedback(now,p)
            guard_reason=self.handoff_guard(now)
            owned_publisher=self.publisher_identity()
            healthy=action=="GO" and guard_reason is None and owned_publisher
            if (action=="HOLD" and guard_reason is None and owned_publisher and armed
                    and st.nav_state==NAV_OFFBOARD and self.pos_control(now)
                    and not land.contact and not land.landed
                    and self.phase not in ("RETURN_ACQUIRE","TAG_FLARE","PAD_CONTACT_WAIT")):
                self.dwell=None
                self.wait_for_feedback(now,p,action)
                last_clock=sim
                continue
            if action=="GO":
                self.wait_for_feedback(now,p,action)
            ev=self.recent("vision",now,.23)
            if self.phase=="RECOVER_SAME_MAP":
                q=self.recent("land_detected",now,2.1)
                sample=self.health[0] if self.health else {}
                landed=ground_ok and ground_stationary(land,q,f04.vel(p))
                fresh=bool(ev and ev.timestamp_sample>begin_stamp and sample.get("sample_wall_us",0)>begin_stamp)
                enu=self.location(p,shift)
                ev_close=bool(ev and all(map(math.isfinite,(*ev.position,*ev.velocity)))
                    and math.dist(f04.xyz(p),ev.position)<=.14 and math.hypot(*ev.velocity)<=.10)
                checks=dict(landed=bool(landed), original_fused=bool(healthy), new_exposure=fresh,
                    inside_board=all(lo<=x<=hi for x,(lo,hi) in zip(enu,BOARD,strict=True)),
                    pressure=bool(self.pressure(sim)), ev_agrees=ev_close,
                    no_drift=math.dist(f04.xyz(pre_board),f04.xyz(p))<=.08,
                    released=st.nav_state!=NAV_OFFBOARD and not ctl.flag_control_offboard_enabled)
                # PX4 publishes unchanged land state only about once per
                # simulator second. Use the already qualified LandLease;
                # the bridge's 0.5 wall-second advisory flag cannot span it.
                ready=all(checks.values())
                if sim>=next_ground_diagnostic:
                    next_ground_diagnostic=sim+.30
                    self.emit("same_map_ground_check",checks=checks,vio_reason=sample.get("reason"),
                        gate_reason=sample.get("gate_reason"),enu=enu,local_ned=f04.xyz(p),
                        vision_sample=ev.timestamp_sample if ev else None,epoch=ep,
                        angular_qualified=angular_ok, window_frames=len(ground_window.samples),
                        window_span_s=(ground_window.samples[-1]-ground_window.samples[0])/1e6 if ground_window.samples else 0.)
                contrary=not (land.landed and land.contact and self.zero(now) and
                    f04.DISARMED==st.arming_state and tilt(att.q)<=15 and
                    math.hypot(*f04.vel(p))<=.08 and checks["inside_board"] and
                    checks["no_drift"] and checks["released"])
                contrary |= bool(ep and ep!=self.pos_epoch) or (len(angular)>=5 and not angular_ok)
                ready_window=ground_window.update(ev.timestamp_sample if ev else None,
                    valid=ready,contrary=contrary,boundary=begin_stamp)
                if ep and ep!=reset_epoch:
                    reset_window=GroundWindow()
                    reset_edge=FusionEdge()
                    reset_epoch=ep
                anchor=self.board_stop_anchor
                pa=self.pressure(sim)
                can_recheck=(anchor is not None and compatible_reset(anchor.epoch,ep)
                             and owned_publisher and fresh and checks["landed"]
                             and checks["inside_board"] and checks["released"] and v.agrees
                             and fusion_flags is not None
                             and decide(replace(v,expected_epoch=ep))[0]=="GO"
                             and matches_anchor(anchor,local=f04.xyz(p),vision=ev.position,
                                 heading=float(p.heading),pressure_pa=pa,
                                 pressure_difference_m=pressure_height_m(pa,anchor.pressure_pa) if pa else None))
                if can_recheck:
                    state=(p.timestamp,p.timestamp_sample,f04.xyz(p),p.heading,f04.resets(p),True)
                    safe_reference,_=reset_edge.step(fusion_flags.timestamp,True,state,ep[0])
                else:
                    safe_reference=False
                    reset_edge=FusionEdge()
                reset_recovered=reset_window.update(ev.timestamp_sample if ev else None,
                    valid=safe_reference,contrary=not safe_reference,boundary=begin_stamp)
                if reset_recovered:
                    # Same coordinate values, new PX4 counters. This path
                    # only runs while disarmed, before creating a new lease.
                    prior_epoch=self.pos_epoch
                    self.pos_epoch=ep
                    self.hpad_frame=replace(self.hpad_frame,epoch=ep)
                    self.fusion_edge=reset_edge
                    self.fusion_ready=True
                    ground_window=reset_window
                    self.emit("ground_px4_reference_requalified",old_epoch=prior_epoch,epoch=ep,
                              anchor_ned=anchor.position,local_ned=f04.xyz(p),vision_ned=[float(x) for x in ev.position])
                if ready_window or reset_recovered:
                    ground=Position(f04.xyz(p),float(p.heading))
                    ground_e=enu
                    yaw0=ground.yaw
                    pressure0=self.pressure(sim)
                    self.completed.append("same_map_new_ground_pose")
                    self.lease=OffboardLease(after_sample_us=int(p.timestamp)-1,reference=ep,status_age_limit=2.21)
                    self.move("RETURN_ACQUIRE",ground_ned=ground.ned,enu=ground_e,pressure_pa=pressure0,
                              new_frames=len(ground_window.samples),
                              exposure_span_s=(ground_window.samples[-1]-ground_window.samples[0])/1e6,
                              epoch=ep,identity=self.mat_epoch)
                elif sim-self.entry_sim>9. or now-self.enter>18.:
                    self.abort("no_qualified_fresh_same_map_pose_on_ground:"+str(sample.get("reason")))
                continue
            if not healthy:
                self.emit("paired_feedback_rejected",reason=guard_reason or feedback_reason or "publisher",
                          flag_sim_age=v.flag_sim_age if math.isfinite(v.flag_sim_age) else None,
                          health_exposure_age_ms=v.health_frame_age_us/1000,ev_current=v.ev_current)
                self.abort(guard_reason or feedback_reason or "same_map_publisher_not_confirmed")
                continue
            if self.phase=="RETURN_ACQUIRE":
                fb=AuthorityFeedback(now,now-self.samples["status"][1],st.nav_state,armed,st.failsafe,
                                     ep,True,int(p.timestamp))
                # Never advance mode/arm on a gyro excursion. While confirmed
                # disarmed and firmly on the board, restart the neutral prestream
                # and let a brief contact impulse leave the source window.
                if ground_stopped and not arm_sent and not angular_ok:
                    if angular_wait is None:
                        angular_wait=now
                        self.emit("ground_gyro_settle",source_samples=len(angular),
                                  peak_deg_s=math.degrees(max(angular)) if angular else None)
                    if now-angular_wait>.60 or now-self.enter>11:
                        self.abort("ground_gyro_not_settled")
                    elif self.lease.stage=="PRESTREAM":
                        self.lease=OffboardLease(after_sample_us=int(p.timestamp)-1,reference=ep,status_age_limit=2.21)
                        self.goal=ground
                        self.position(ground)
                    elif self.lease.update(fb,neutral_published=True)=="RELEASE":
                        self.abort("second_ground_offboard_not_safe_or_unconfirmed")
                    else:
                        self.position(ground)
                    continue
                # No positive motion is assumed after the arm request until
                # the existing ground and complete-window checks pass.
                if len(angular)<5 and (arm_sent and st.nav_state==NAV_OFFBOARD
                        and self.pos_control(now) and land.contact and land.landed and tilt(att.q)<=15):
                    if angular_wait is None:
                        angular_wait=now
                        self.emit("ground_gyro_wait",source_samples=len(angular))
                    if now-angular_wait>.20:
                        self.abort("ground_gyro_window_timeout")
                    elif arm_sent or self.goal is ground:
                        self.position(ground)
                    continue
                angular_wait=None
                if arm_sent:
                    # Once sent, positive idle speed can precede the armed
                    # status sample. Keep only the neutral target until the
                    # matching ACK and a fresh real armed status both arrive.
                    if (self.command.result not in (0,None) or now-self.command.mono_s>3
                            or not self.pos_control(now) or st.nav_state!=NAV_OFFBOARD
                            or not land.contact or not land.landed or not angular_ok or tilt(att.q)>15):
                        self.abort("second_arm_ack_mode_or_contact_unconfirmed")
                    else:
                        self.position(ground)
                        if (self.command.result==0 and armed
                                and st.timestamp>self.command.status_us):
                            self.completed.append("fresh_position_offboard_and_arm")
                            self.move("RELAUNCH",anchor=ground.ned,yaw=yaw0)
                    continue
                if self.tof_enabled and ground_ok and math.hypot(*f04.vel(p))<=.05:
                    if board_tof.value is None:
                        baseline=board_tof.collect(self.tof_ray(sim,now,p,att),
                            visual_height=ground.ned[2]-float(p.z),expected_contact=SITL_PAD_CONTACT_M)
                        if baseline is not None:
                            self.emit("tof_surface_anchor",surface="board",body_contact_clearance_m=baseline)
                elif board_tof.value is None:
                    board_tof.samples.clear()
                action=self.lease.update(fb,neutral_published=self.goal is ground)
                if not ground_ok or action=="RELEASE" or now-self.enter>11:
                    self.emit("second_ground_offboard_guard",ground=ground_ok,reason=self.lease.reason,
                              status=st.arming_state,mode=st.nav_state,land=land.landed,zero=self.zero(now),
                              gyro=angular_ok,gyro_samples=len(angular),
                              peak_rate_deg=math.degrees(max(angular)) if angular else None,tilt=tilt(att.q))
                    self.abort("second_ground_offboard_not_safe_or_unconfirmed")
                    continue
                self.goal=ground
                self.position(ground)
                if action=="REQUEST_OFFBOARD":
                    f04.Control.send(self,"OFFBOARD",st)
                if (action in ("ALLOW_ARM_CHECKS","OFFBOARD_OWNED") and self.pos_control(now)
                        and st.pre_flight_checks_pass and not arm_sent):
                    f04.Control.send(self,"ARM",st)
                    arm_sent=True
                continue
            actual=f04.xyz(p)
            velocity=f04.vel(p)
            airborne=not land.landed and not land.contact
            if not (armed and st.nav_state==NAV_OFFBOARD and self.pos_control(now)):
                self.abort("actual_position_offboard_lost")
                continue
            height_raw=self.pressure(sim)
            if self.phase=="SINGLE_TAG_STAGE":
                enu=self.location(p)
                radius=math.dist(enu[:2],PAD[:2])
                if (not airborne or radius>.115 or not PAD[2]+.13<=enu[2]<=PAD[2]+1.03
                        or sim-self.entry_sim>38 or height_raw is None):
                    self.emit("single_tag_staging_guard",enu=enu,horizontal_m=radius,
                              pressure_valid=height_raw is not None)
                    self.abort("single_tag_staging_unqualified")
                    continue
                target=PAD[2]+.90
                final_yaw=self.hpad_frame.yaw_to_ned(0.,epoch=self.pos_epoch)
                # Stay at the startup heading so this fixture tests descending,
                # independently of a low-altitude turn and its VIO coverage.
                ned=self.to_ned((*PAD[:2],min(enu[2]+.10,target)))
                self.goal=Position(ned,final_yaw)
                self.position(self.goal)
                ready=(abs(enu[2]-target)<=.055 and radius<=.055 and math.hypot(*velocity)<.085
                       and abs(f04.angle(final_yaw,p.heading))<.08)
                if self.sustained(sim,ready,.55):
                    self.completed.append("single_tag_staging_reached")
                    (self.directory/"return_tag_search").touch()
                    self.move("TAG_ACQUIRE",enu=enu,approach_correction_enu=pad_corr,
                              last_front_exposure_us=None,profile=self.profile)
                continue
            if self.phase=="RELAUNCH":
                height=pressure_height_m(height_raw,pressure0) if height_raw else None
                target=self.turn_height-ground_e[2]
                up=ground.ned[2]-float(p.z)
                if math.dist(actual[:2],ground.ned[:2])>.14 or sim-self.entry_sim>24 or height is None:
                    self.emit("vertical_relaunch_guard",horizontal_m=math.dist(actual[:2],ground.ned[:2]),
                              max_horizontal_m=.14,elapsed_sim_s=sim-self.entry_sim,pressure_height=height,
                              newest_pressure_source_us=self.pressure_us,estimate_up_m=up)
                    self.abort("vertical_relaunch_outside_qualified_column")
                    continue
                height_cmd=(climb_ramp(sim-self.entry_sim,target) if self.all_routes
                            else min(target,(sim-self.entry_sim)*.22))
                next_down=ground.ned[2]-height_cmd
                corrected_up=up
                if self.tof_enabled:
                    ray=self.tof_ray(sim,now,p,att)
                    same_ground=(ray is not None and math.dist(ray.hit_ned[:2],ground.ned[:2])<.18)
                    bias,source,measured=lift_tof_aid.update(dt=dt,anchor=board_tof.value,
                        ray=ray,height=up,surface_ok=same_ground)
                    corrected_up=up+bias
                    original_down=next_down
                    next_down=climb_setpoint(next_down,bias,ground_down=ground.ned[2],target_up=target)
                    self.record(self.feedback,"tof_relaunch",source=source,tof_up_m=measured,
                                fused_up_m=up,corrected_up_m=corrected_up,bias_m=bias,
                                setpoint_delta_down_m=next_down-original_down,exposure_us=ray.stamp if ray else None)
                self.position(Position((*ground.ned[:2],next_down),yaw0))
                ok=(airborne and abs(target-corrected_up)<.10 and abs(target-up)<.13 and abs(target-height)<.27
                    and math.hypot(*velocity)<.13)
                if self.sustained(sim,ok,1.5):
                    settle_ned=actual
                    yaw_plan=float(p.heading)
                    turn_yaw=heading_to_pad(actual[:2],self.hpad_frame.ned_origin[:2])
                    origin_enu=self.location(p,shift)
                    low,high,_=self.turn_bounds
                    turn_recovery=TurnRecovery(TurnSpace(origin_enu,self.delta,low,high))
                    self.completed.append("vertical_relaunch_and_hover")
                    self.move("TURN_HPAD",relative_height=up,pressure_relative_height=height,target_yaw=turn_yaw,
                              turn_origin_enu=origin_enu,clearance_enu=(low,high),hold_ned=settle_ned)
                    turn_last=sim
                continue
            if not airborne and self.phase not in ("TAG_FLARE","PAD_CONTACT_WAIT"):
                self.abort("unexpected_contact_on_return")
                continue
            if self.phase=="TURN_HPAD":
                d=f04.angle(turn_yaw,p.heading)
                up=ground.ned[2]-settle_ned[2]
                f04.atomic_json(marker,dict(sim_us=round(sim*1e6),begin_us=round(self.entry_sim*1e6),
                                           height=up+.03415,epoch=att.quat_reset_counter))
                row=f04.load_json(self.directory/"turn_down_hold.json")
                obs=False
                drift=None
                turn_sample=None
                if row:
                    try:
                        t=row["exposure_us"]/1e6
                        off=tuple(row["offset_enu_m"])
                        flow_up=float(row["height_change_m"])
                        obs=(row["epoch"]==att.quat_reset_counter and 0<=sim-t<=.24
                             and 0<=now-row["rx_mono_us"]/1e6<=.37 and row["inliers"]>=22
                             and len(off)==2 and all(map(math.isfinite,(*off,flow_up))))
                        if obs and turn_frame is None:
                            turn_frame=row["reference_us"]
                        obs=obs and row["reference_us"]==turn_frame
                        if obs:
                            drift=math.hypot(*off)
                            turn_last=sim
                            n,e=f04.ne(off,self.delta)
                            turn_sample=TurnObservation(row["exposure_us"],(n,e),flow_up)
                            raw=(actual[0]-settle_ned[0]-n,actual[1]-settle_ned[1]-e,
                                 actual[2]-settle_ned[2]+flow_up)
                            turn_corr=tuple(x+clamp(min(1.,dt/.22)*(y-x),-.28*dt,.28*dt)
                                            for x,y in zip(turn_corr,raw))
                    except (TypeError,ValueError,KeyError):
                        obs=False
                recovery=turn_recovery.step(sim=sim,actual=actual,heading=p.heading,velocity=velocity,
                                            observation=turn_sample if obs else None,angular_ok=angular_ok)
                if recovery.action=="RESUME":
                    # Seed the NED bias from the now-stable observation.
                    # The next TURN tick then targets close to this position.
                    turn_corr=raw
                failure=recovery.reason if recovery.action=="STOP" else (
                    "airborne_turn_attitude_outside_clearance" if tilt(att.q)>self.turn_bounds[2] else
                    "airborne_turn_camera_timeout" if sim-turn_last>1.3 else
                    "airborne_turn_reference_divergence" if math.hypot(*turn_corr)>.62 else
                    "airborne_turn_timeout" if sim-self.entry_sim>53 else "")
                if not failure:
                    if recovery.action!="TRACK":
                        yaw_plan=recovery.yaw
                        self.position(Position(recovery.target_ned,yaw_plan),
                                      feedforward=recovery.velocity_feedforward_ned)
                        if recovery.entered or recovery.action=="RESUME":
                            self.emit("turn_recovery_start" if recovery.entered else "turn_recovery_resume",
                                      down_drift_m=drift,camera_speed_m_s=recovery.camera_speed_m_s,
                                      held_yaw=yaw_plan,goal_ned=recovery.target_ned,braking_room_m=recovery.braking_room_m)
                        turn_settled.clear()
                    else:
                        pending=f04.angle(turn_yaw,yaw_plan)
                        station=tuple(x+y for x,y in zip(settle_ned,turn_corr,strict=True))
                        if recovery.target_ned is not None:
                            station=(*recovery.target_ned[:2],station[2])
                        if (obs and not row["first"] and math.hypot(*velocity)<.16
                                and abs(f04.angle(yaw_plan,p.heading))<.135 and abs(flow_up)<.14):
                            cap=yaw_cap(recovery,drift) if self.all_routes else YAW_BASE
                            turn_step=cap*dt*recovery.yaw_rate_scale
                            yaw_plan=math.remainder(yaw_plan+clamp(pending,-turn_step,turn_step),math.tau)
                        self.position(Position(station,yaw_plan),feedforward=recovery.velocity_feedforward_ned)
                self.record(self.feedback,"return_turn",hold_ned=settle_ned,actual_ned=actual,yaw_plan=yaw_plan,
                            actual_yaw=p.heading,desired_yaw=turn_yaw,off_center_m=math.dist(actual,settle_ned),
                            down_drift_m=drift,down_valid=obs,down_height_change_m=flow_up if obs else None,
                            correction_ned=turn_corr,velocity_ned_m_s=velocity,
                            down_exposure_us=turn_sample.exposure_us if obs else None,
                            recovery_action=recovery.action,recovery_reason=recovery.reason,angular_ok=angular_ok,
                            camera_speed_m_s=recovery.camera_speed_m_s,outward_speed_m_s=recovery.outward_speed_m_s,
                            camera_velocity_ned=recovery.camera_velocity_ned,braking_room_m=recovery.braking_room_m,
                            recovery_feedforward_ned=recovery.velocity_feedforward_ned,
                            floor_lock_active=recovery.action=="TRACK" and recovery.target_ned is not None,
                            yaw_rate_scale=recovery.yaw_rate_scale)
                if failure:
                    self.abort(failure)
                    continue
                if recovery.action!="TRACK":
                    continue
                stable=abs(pending)<.04 and abs(d)<=math.radians(10) and angular_ok and math.hypot(*velocity)<.13
                if not stable:
                    turn_settled.clear()
                elif obs and not row["first"] and (not turn_settled or t>turn_settled[-1][0]):
                    if turn_settled and t-turn_settled[-1][0]>.39:
                        turn_settled.clear()
                    if drift<.085 and abs(flow_up)<.11:
                        turn_settled.append((t,off,flow_up))
                    else:
                        turn_settled.clear()
                recent_turn=[q for q in turn_settled if sim-q[0]<=1.8]
                settled_flow=(obs and len(recent_turn)>=7 and recent_turn[-1][0]-recent_turn[0][0]>=1.0
                              and max(math.dist(q[1],recent_turn[-1][1]) for q in recent_turn)<.034)
                if stable and settled_flow:
                    self.completed.append("airborne_turn")
                    marker.unlink(missing_ok=True)
                    (self.directory/"return_front_search").touch()
                    self.move("RETURN_ROUTE",yaw_error_deg=math.degrees(d),down_camera_drift_m=drift,
                              correction_ned=turn_corr)
                continue
            if self.phase=="RETURN_ROUTE":
                if sim-self.entry_sim>125:
                    self.abort("return_route_timeout")
                    continue
                raw=self.location(p)
                blend=clamp((raw[0]-20.61)/(24.18-20.61),0.,1.)
                yaw_corr=self.velocity_enu(turn_corr)
                corr=tuple(x*blend-y for x,y in zip(shift,yaw_corr,strict=True))
                base_enu=tuple(a+b for a,b in zip(raw,corr,strict=True))
                leg=self.return_path[leg_n]
                guard=self.guard_status(now)
                qualified=(ev is not None and v.agrees and guard is not None and guard["action"]=="PASS")
                hold=return_position_hold.step(now=now,healthy=qualified,
                    sample_us=int(ev.timestamp_sample) if ev is not None else None,speed=math.hypot(*velocity))
                used=None
                if hold=="TRACK" and leg.name=="west_cruise" and not corridor.active:
                    row=self.front_tag(sim,now,att,p)
                    enu_velocity=self.velocity_enu(velocity)
                    if front_wait is not None and not front.engaged:
                        used=front.stationary(row,sim_us=round(sim*1e6),local_enu=base_enu,
                                              velocity_enu=enu_velocity,dt=dt,agrees=v.agrees,
                                              envelope=self.front_envelope)
                        if used is not None:
                            self.emit("front_tag_stationary_registration",exposure_us=used,
                                      offset_enu=front.offset,planned_offset_enu=front.registered,
                                      tag_enu=row["xyz"],base_enu=base_enu,
                                      samples=len(front.stationary_samples))
                    else:
                        if front.registered is not None and (not v.agrees or row is None
                                or not self.front_envelope.contains(row["xyz"])):
                            row=None
                        _,used=front.step(row,sim_us=round(sim*1e6),local_enu=base_enu,
                                          velocity_enu=enu_velocity,dt=dt)
                # While still calibrating, keep the previous guard and the
                # same physical hover target. Apply the correction to the
                # route and its clearance check together only once qualified.
                if front.engaged:
                    corr=(corr[0]+front.offset[0],corr[1]+front.offset[1],corr[2])
                enu=tuple(a+b for a,b in zip(raw,corr,strict=True))
                previous=self.return_path[leg_n-1] if leg_n>0 else None
                guard_leg=leg
                if front.registered is not None:
                    if leg.name=="west_cruise":
                        guard_leg=self.front_envelope
                    elif previous is not None and previous.name=="west_cruise":
                        previous=self.front_envelope
                if hold!="TRACK":
                    candidates=(guard_leg,) if previous is None else (guard_leg,previous)
                    if not any(within(item,enu,RECOVERY_MARGIN_M) for item in candidates):
                        self.abort("return_outside_surveyed_corridor")
                        continue
                    if hold=="STOP":
                        self.abort("return_position_recovery_timeout")
                        continue
                    self.dwell=None
                    speed=0.
                    if return_hold_pose is None:
                        return_hold_pose=Position(actual,turn_yaw)
                        self.emit("return_position_hold",enu=enu,vio_guard=guard["reason"] if guard else None,
                                  sources_agree=v.agrees)
                    self.goal=return_hold_pose
                    self.position(self.goal)
                    if hold=="RESUME":
                        self.emit("return_position_resumed",enu=enu)
                        return_hold_pose=None
                    continue
                decision=corridor.step(sim=sim,point=enu,speed=math.hypot(*velocity),leg=guard_leg,
                                      previous=previous,
                                      agrees=v.agrees,source_us=int(ev.timestamp_sample) if ev else None)
                if decision.action!="TRACK":
                    speed=0.
                    self.dwell=None
                    if decision.action!=corridor_mode:
                        self.emit("return_corridor_recovery",leg=leg.name,enu=enu,error=leg.error(enu),
                                  action=decision.action,reason=decision.reason,sources_agree=v.agrees)
                    corridor_mode=decision.action
                    if decision.action=="STOP":
                        self.emit("return_corridor_error",leg=leg.name,enu=enu,error=leg.error(enu))
                        self.abort(decision.reason)
                        continue
                    if decision.action=="HOLD":
                        if corridor_hold is None:
                            corridor_hold=Position(actual,turn_yaw)
                        self.goal=corridor_hold
                        self.position(self.goal)
                        continue
                    corridor_hold=None
                    if decision.action=="RECENTER":
                        correction_target=tuple(a-b for a,b in zip(decision.target_enu,corr,strict=True))
                        self.goal=Position(self.to_ned(correction_target),turn_yaw)
                        self.position(self.goal)
                        continue
                else:
                    corridor_hold=corridor_mode=None
                if leg.name=="west_cruise" and not front.engaged and (front_wait is not None or base_enu[0]<=15.35):
                    if front_wait is None:
                        front_wait=sim
                        front_hold=Position(actual,turn_yaw)
                        self.emit("front_tag_wait_in_corridor",enu=base_enu)
                    speed=0.
                    self.goal=front_hold
                    self.position(self.goal)
                    if sim-front_wait>STATIONARY_WAIT_S:
                        self.abort("return_front_tag_unqualified_in_view")
                    continue
                rolling=(self.all_routes and leg.name in ("climb_corridor","return_crest"))
                motion=leg.track(enu,self.velocity_enu(velocity),speed,dt,fly_through=rolling)
                speed=motion.speed
                self.record(self.feedback,"return_route_motion",leg=leg.name,actual_enu=enu,
                            speed_m_s=motion.speed,observed_speed_m_s=motion.observed_speed,
                            remaining_m=motion.remaining, corridor_error=leg.error(enu))
                target=tuple(a-b for a,b in zip(motion.point,corr,strict=True))
                self.goal=Position(self.to_ned(target),turn_yaw)
                ff=motion.feedforward
                self.position(self.goal,feedforward=(*f04.ne(ff,self.delta),-ff[2]))
                if used is not None:
                    if front_evidence is None:
                        self.completed.append("front_tag_return_guided")
                        self.emit("front_tag_takeover",landmark=REAR_IDENTITY,exposure_us=used,
                                  enu=enu,correction_enu=front.offset)
                    if used!=front_evidence:
                        self.record(self.feedback,"front_tag_setpoint",exposure_us=used,
                                    front_enu=row["xyz"],correction_enu=front.offset,goal_ned=self.goal.ned)
                        front_evidence=used
                ok=math.dist(enu,leg.end)<.058 and math.hypot(*velocity)<.09 and dt<=.12
                if rolling:
                    following=self.return_path[leg_n+1]
                    next_leg=dt<=.12 and can_join(leg,following,enu,velocity,speed_cap=.36)
                else:
                    next_leg=self.sustained(sim,ok,.30)
                if next_leg:
                    self.emit("return_waypoint",leg=leg.name,enu=enu,speed=math.hypot(*velocity))
                    if rolling:
                        self.emit("route_join",direction="return",from_leg=leg.name,to_leg=following.name,
                                  observed_speed_m_s=math.hypot(*velocity))
                        speed=carry_horizontal(leg,following,speed)
                    else:
                        speed=0.
                    leg_n+=1
                    self.dwell=None
                    if leg.name=="pad_top":
                        self.completed.append("hpad_approach_reached")
                        pad_corr=corr
                        (self.directory/"return_tag_search").touch()
                        self.move("TAG_ACQUIRE",enu=enu,approach_correction_enu=pad_corr,
                                  last_front_exposure_us=front_evidence)
                continue
            if self.phase in ("TAG_ACQUIRE","TAG_DESCEND"):
                sim_us=round(sim*1e6)
                hit=self.tag(sim,now,att,p,pad_corr)
                if hit and self.tag_window and hit[0].identity!=self.tag_window.identity:
                    self.abort("tag_reference_changed")
                    continue
                if self.phase=="TAG_DESCEND":
                    exposure=hit[0].exposure_us if hit else None
                    check=descent_watch.check(now_us=sim_us,exposure_us=exposure)
                    if check.failure:
                        if self.all_routes:
                            self.record(self.feedback,"flare_checkout",decision=check.failure,
                                        count=len(checkout),exposure_us=exposure)
                        self.abort(check.failure)
                        continue
                    if check.reset_window:
                        self.tag_window.update(None,now_us=sim_us,now_mono_s=now,position_offboard=True)
                        checkout.clear()
                    if not check.use_tag:
                        if self.all_routes:
                            self.record(self.feedback,"flare_checkout",decision="wait_tag",
                                        reset_window=check.reset_window,count=len(checkout),exposure_us=exposure)
                        if tag_hold is None:
                            tag_hold=Position(actual,self.goal.yaw)
                            tag_pause_us=sim_us
                            self.emit("down_tag_descent_paused",last_exposure_us=descent_watch.last_us)
                        self.position(tag_hold)
                        continue
                    if tag_hold is not None:
                        self.emit("down_tag_feedback_restored",exposure_us=exposure,
                                  paused_sim_s=(sim_us-tag_pause_us)/1e6)
                        tag_hold=tag_pause_us=None
                elif hit is None:
                    if self.tag_window and self.tag_window.last is not None and sim_us-self.tag_window.last>240_000:
                        self.tag_window.update(None,now_us=sim_us,now_mono_s=now,position_offboard=True)
                        pad_samples.clear()
                    if sim-self.entry_sim>16:
                        self.abort("down_tag_observation_missing_or_stale")
                    else:
                        self.goal=Position((*self.goal.ned[:2],actual[2]),self.goal.yaw)
                        self.position(self.goal)
                    continue
                tag,tag_enu=hit
                tag_last=tag.exposure_us/1e6
                final_yaw=self.hpad_frame.yaw_to_ned(0. if landing_only else math.pi,epoch=self.pos_epoch)
                if self.tag_window is None:
                    self.tag_window=TerminalGate(tag.identity)
                eligible=self.tag_window.update(tag,now_us=sim_us,now_mono_s=now,position_offboard=True)
                if abs(f04.angle(final_yaw,p.heading))>.12:
                    self.position(Position((*self.goal.ned[:2],actual[2]),final_yaw))
                    if self.phase=="TAG_ACQUIRE" and sim-self.entry_sim>16:
                        self.abort("pad_heading_not_settled")
                    continue
                tag_enu_now=tuple(x+(sim-tag_last)*v for x,v in
                                  zip(tag_enu,self.velocity_enu(velocity),strict=True))
                xy=self.pad_xy(actual,tag_enu_now)
                raw=self.location(p,pad_corr)
                if math.dist(tag_enu[:2],PAD[:2])>.22:
                    self.abort("pad_tag_outside_qualified_shaft")
                    continue
                if self.phase=="TAG_ACQUIRE":
                    # Registration on approach is independent of the drifted
                    # map height. Require live Tag/pressure agreement at a
                    # fixed altitude before permitting any descent.
                    if not pad_samples or tag.exposure_us>pad_samples[-1][0]:
                        if pad_samples and tag.exposure_us-pad_samples[-1][0]>250_000:
                            pad_samples.clear()
                        if height_raw is not None and math.hypot(*velocity)<.14:
                            observed_height=PAD[2]+pressure_height_m(height_raw,self.p0)
                            pad_samples.append((tag.exposure_us,tag_enu[2],observed_height,tag_enu[:2]))
                        else:
                            pad_samples.clear()
                    self.goal=Position((*xy,actual[2]),final_yaw)
                    self.position(self.goal)
                    enough=(len(pad_samples)>=6 and pad_samples[-1][0]-pad_samples[0][0]>=450_000 and
                            max(q[1] for q in pad_samples)-min(q[1] for q in pad_samples)<=.04 and
                            abs(statistics.median(q[1]-q[2] for q in pad_samples))<=.19)
                    if not (eligible and enough and tag.center_error_m<=.045):
                        if sim-self.entry_sim>16:
                            self.emit("pad_registration_unqualified", samples=len(pad_samples),
                                tag_z=tag_enu[2],map_z=raw[2],
                                pressure_z=pad_samples[-1][2] if pad_samples else None)
                            self.abort("pad_tag_and_independent_height_unconfirmed")
                        continue
                elif abs(raw[2]-tag_enu[2])>.15:
                    self.abort("pad_tag_height_reference_changed")
                    continue
                if self.phase=="TAG_ACQUIRE" and eligible:
                    # Retain the map/estimator epoch. This independent Tag
                    # residual only places the terminal setpoints.
                    bare=self.location(p)
                    pad_corr=tuple(a-b for a,b in zip(tag_enu,bare,strict=True))
                    tag_calibrated=True
                    raw=tag_enu
                    self.completed.append("down_tag_centered")
                    descent_watch=DescentWatch(start_us=sim_us,exposure_us=tag.exposure_us)
                    self.move("TAG_DESCEND",centering_error=tag.center_error_m,id=0,
                              terminal_correction_enu=pad_corr,target_body_enu=PAD,
                              last_front_exposure_us=front_evidence,exposure_us=tag.exposure_us)
                # Direct visual height control while ID 0 is in view. Stop
                # descending early enough to retain the whole square for checkout.
                centered=eligible and tag.center_error_m<=.05
                zgoal=actual[2]+clamp(tag_enu_now[2]-PAD[2]-.217,-.03,.105) if centered else actual[2]
                self.goal=Position((*xy,zgoal),final_yaw)
                self.position(self.goal)
                if self.tof_enabled and self.phase=="TAG_DESCEND" and pad_tof.value is None:
                    if centered and math.hypot(*velocity)<.06:
                        ray=self.tof_ray(sim,now,p,att)
                        # Use the current Tag alignment to project onto the deck.
                        corr=tuple(a-b for a,b in zip(tag_enu_now,self.location(p),strict=True))
                        baseline=pad_tof.collect(ray if self.tof_on_pad(ray,corr) else None,
                            visual_height=tag_enu_now[2]-PAD[2],expected_contact=SITL_PAD_CONTACT_M)
                        if baseline is not None:
                            self.emit("tof_surface_anchor",surface="hpad",body_contact_clearance_m=baseline)
                    else:
                        pad_tof.samples.clear()
                if self.all_routes and self.phase=="TAG_DESCEND":
                    self.record(self.feedback,"flare_checkout",decision="sample",
                                eligible=eligible,centered=centered,tag_calibrated=tag_calibrated,
                                pressure_pa=height_raw,exposure_us=tag.exposure_us,
                                tag_up_m=tag_enu[2]-PAD[2],tag_error_m=tag.center_error_m,
                                speed_m_s=math.hypot(*velocity),vertical_disagreement_m=abs(raw[2]-tag_enu[2]),
                                count=len(checkout))
                if self.phase=="TAG_DESCEND" and centered and tag_calibrated and height_raw and (
                        .178<=tag_enu[2]-PAD[2]<=.247 and tag.center_error_m<=.035
                        and math.hypot(*velocity)<.060 and abs(raw[2]-tag_enu[2])<=.13):
                    if not checkout or checkout[-1].exposure_us<tag.exposure_us:
                        if checkout and tag.exposure_us-checkout[-1].exposure_us>200_000:
                            checkout.clear()
                        checkout.append(CheckoutSample(tag.exposure_us,tag_enu_now[2]-PAD[2],height_raw,actual[:2],actual[2]))
                    if len(checkout)>=6 and checkout[-1].exposure_us-checkout[0].exposure_us>=450_000:
                        anchor=PadHeightAnchor.from_checkout(checkout)
                        agree=max(abs(pressure_height_m(q.pressure_pa,anchor.pressure_pa)
                                      -(q.tag_up_m-anchor.pressure_anchor_up_m)) for q in checkout)
                        window_xy=max(math.dist(q.xy_ned,actual[:2]) for q in checkout)
                        if self.all_routes:
                            self.record(self.feedback,"flare_checkout",decision="window",
                                        pressure_tag_disagreement_m=agree,xy_scatter_m=window_xy,
                                        count=len(checkout),exposure_us=tag.exposure_us)
                        if agree<=.10 and window_xy<=.025:
                            height_anchor=anchor
                            flare_xy=flare_origin=xy
                            # The last stationary Tag alignment remains
                            # usable when the Tag falls out of view near H.
                            flare_tof_corr=tuple(a-b for a,b in zip(tag_enu_now,self.location(p),strict=True))
                            self.final_tag=dict(exposure_us=tag.exposure_us,enu=tag_enu,error_m=tag.center_error_m,
                                                height_above_contact=anchor.pressure_anchor_up_m,
                                                pressure_pa=anchor.pressure_pa,contact_down_m=anchor.contact_down_m,
                                                window=len(checkout))
                            flare_started=sim
                            self.move("TAG_FLARE",**self.final_tag)
                else:
                    checkout.clear()
                continue
            if self.phase in ("TAG_FLARE","PAD_CONTACT_WAIT"):
                deadline=contact_wait.deadline(sim,flare_started)
                if deadline:
                    self.abort(deadline)
                    continue
                if math.dist(actual[:2],flare_xy)>.065 or math.hypot(*velocity[:2])>.11:
                    self.abort("terminal_contact_drift_limit")
                    continue
                hit=self.tag(sim,now,att,p,pad_corr) if not land.contact else None
                tag_up=None
                flare_centered=True
                if hit:
                    tag,tag_enu=hit
                    if tag.identity!=self.tag_window.identity:
                        self.abort("tag_reference_changed_in_flare")
                        continue
                    enu_now=tuple(x+(sim-tag.exposure_us/1e6)*v for x,v in
                                  zip(tag_enu,self.velocity_enu(velocity),strict=True))
                    tag_up=enu_now[2]-PAD[2]
                    update=self.pad_xy(actual,enu_now,max_step=.04)
                    if math.dist(update,flare_origin)>.065:
                        self.abort("tag_flare_lateral_reference_shift")
                        continue
                    if self.phase=="TAG_FLARE":
                        flare_xy=update
                    flare_centered=tag.center_error_m<=.035
                    if self.tof_enabled and flare_centered:
                        flare_tof_corr=tuple(a-b for a,b in zip(enu_now,self.location(p),strict=True))
                    if tag.exposure_us>self.final_tag["exposure_us"]:
                        self.final_tag.update(exposure_us=tag.exposure_us,enu=tag_enu,error_m=tag.center_error_m)
                        self.record(self.feedback,"down_tag_flare_setpoint",exposure_us=tag.exposure_us,
                                    body_error_m=tag.center_error_m,goal_xy_ned=flare_xy)
                # Phase guards above already require fresh, same-epoch EV and
                # valid PX4 fusion. Compare their heights at the same time.
                ev_down=None
                if ev is not None:
                    dt_ev=(int(p.timestamp_sample)-ev.timestamp_sample)/1e6
                    if -.10<=dt_ev<=.35:
                        ev_down=float(ev.position[2]+dt_ev*ev.velocity[2])
                height=check_height(height_anchor,local_down_m=actual[2],vision_down_m=ev_down,
                                    tag_up_m=tag_up,pressure_pa=height_raw)
                xy_error=math.dist(actual[:2],flare_xy)
                sample_us=int(p.timestamp_sample)
                tof_bias=0.
                tof_used=False
                if self.tof_enabled:
                    ray=self.tof_ray(sim,now,p,att)
                    tof_bias,source,measured=pad_tof_aid.update(dt=dt,anchor=pad_tof.value,
                        ray=ray,height=height.fused_m,
                        surface_ok=not height.reason and flare_centered and self.tof_on_pad(ray,flare_tof_corr))
                    tof_used=source=="aided"
                    self.record(self.feedback,"tof_terminal",source=source,tof_up_m=measured,
                                fused_up_m=height.fused_m,bias_m=tof_bias,
                                exposure_us=ray.stamp if ray else None)
                self.record(self.feedback,"flare_height",fused_m=height.fused_m,vision_m=height.vision_m,
                            tag_m=height.tag_m,baro_m=height.baro_m,baro_status=height.baro_status,reason=height.reason,
                            xy_error_m=xy_error,velocity=velocity,centered=flare_centered,local_sample_us=sample_us)
                self.goal=Position((*flare_xy,actual[2]),self.goal.yaw)
                if height.reason:
                    contact_wait.reset_entry()
                    self.dwell=None
                    if flare_conflict_at is None:
                        flare_conflict_at=sim
                        flare_hold=Position(actual,self.goal.yaw)
                        self.emit("flare_height_hold",reason=height.reason)
                    if sim-flare_conflict_at>=DISAGREEMENT_S:
                        self.abort("terminal_"+height.reason)
                    else:
                        self.position(flare_hold)
                    continue
                flare_conflict_at=flare_hold=None
                wait=contact_wait.update(sim,sample_us=sample_us,height=height,
                                         xy_error_m=xy_error,velocity=velocity,centered=flare_centered)
                if wait.failure:
                    self.abort(wait.failure)
                    continue
                if wait.enter:
                    self.move("PAD_CONTACT_WAIT",fused_height_m=height.fused_m,vision_height_m=height.vision_m,
                              xy_error_m=xy_error,velocity=velocity,locked_xy_ned=flare_xy)
                if self.sustained(sim,ground_stationary(land,self.recent("land_detected",now,2.1),velocity),
                                  SETTLED_DWELL_S):
                    self.emit("planned_hpad_contact",ned=actual,fused_height_above_pad=height.fused_m,
                              baro_height_above_pad=height.baro_m,baro_status=height.baro_status)
                    f04.Control.send(self,"DISARM",st)
                    self.move("PAD_DISARM")
                elif not flare_centered:
                    self.position(self.goal)
                elif self.phase=="PAD_CONTACT_WAIT" or land.contact or (
                        height.near_contact and (not tof_used or height.fused_m+tof_bias<=.082)):
                    self.position(self.goal,landing=True)
                else:
                    down_step=landing_step(height.fused_m,tof_bias) if tof_used else .085
                    self.position(Position((*flare_xy,actual[2]+down_step),self.goal.yaw))
                    if tof_used:
                        baseline=.085 if not height.near_contact else None
                        self.record(self.feedback,"tof_terminal_command",source="aided",
                                    setpoint_delta_down_m=down_step-baseline if baseline is not None else None,
                                    changed_descent_mode=bool(height.near_contact),
                                    exposure_us=ray.stamp)
                continue
            self.abort("unknown_continuation_state")
        self.abort("continuous_wall_watchdog")
        return self.report("continuous_wall_watchdog")



def main():
    import argparse
    import signal
    import traceback

    import rclpy
    from rclpy.executors import SingleThreadedExecutor

    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory",type=Path)
    parser.add_argument("operation",choices=("stage1",))
    args=parser.parse_args()
    if (os.getenv("ROS_DOMAIN_ID")!="63" or os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE")!="LOCALHOST"
            or os.getenv("GZ_PARTITION")!="rm27_mission_preflight_"+args.directory.name
            or os.getenv("RM27_F04_STAGE1")!="1"):
        parser.error("private per-run stage-one launcher required")
    rclpy.init()
    node=Continuous(args.directory,args.operation)
    executor=SingleThreadedExecutor()
    executor.add_node(node)
    signal.signal(signal.SIGUSR1,lambda *_:setattr(node,"human_stop",True))
    (args.directory/"flight_pid.txt").write_text(f"{os.getpid()}\n")
    try:
        return node.flight(executor)
    except Exception as error:
        node.abort(type(error).__name__+": "+str(error))
        traceback.print_exc()
        end=time.monotonic()+25.
        while node.any_armed and time.monotonic()<end:
            executor.spin_once(timeout_sec=.05)
            status=node.recent("status",time.monotonic(),1.18)
            if status and status.arming_state==f04.DISARMED and node.zero(time.monotonic()):
                break
        return node.finish("adapter_exception")
    finally:
        executor.remove_node(node)
        executor.shutdown()
        if node.gz is not None:
            for topic in node.gz_topics:
                node.gz.unsubscribe(topic)
            node.gz=None
        for stream in (node.events,node.pressure_log,node.feedback,node.targets,node.stereo_delivery):
            if stream is not None:
                stream.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__=="__main__":
    raise SystemExit(main())
