"""Isolated H-pad controller: surveyed Tag hold with separate motion excitation."""
import csv
import math
import os
from pathlib import Path
import sys
import time

exp=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(exp/"handoff_guard"))
from pilot import GuardPilot, base
from rosgraph_msgs.msg import Clock
from rclpy.qos import qos_profile_sensor_data


def cap(n, limit):
    return max(-limit,min(limit,n))


class PadPilot(GuardPilot):
    def __init__(self,args):
        self.motion=os.environ.get("PAD_PROFILE","roll")
        if self.motion not in ("roll","soft_roll","vertical","roll_vertical","paired"):
            raise ValueError("unknown pad profile")
        self.tag_brake=os.environ.get("PAD_TAG_BRAKE")=="1"
        self.brake_since=None
        self.pair_pwm=int(os.environ.get("PAD_PAIR_PWM","265"))
        if not 220<=self.pair_pwm<=280:
            raise ValueError("roll pulse must be within the experiment envelope")
        (Path(args.log).parent/"pad_profile.txt").write_text(
            f"profile={self.motion}\npair_pwm={self.pair_pwm}\ntag_brake={int(self.tag_brake)}\nright_target_m=0.13\nprofile_detail=pitch_feedback_with_exposure_age_and_body_attitude\n")
        self.pad_log=(Path(args.log).parent/"pad_hold.csv").open("w",buffering=1,newline="")
        self.pad_writer=csv.writer(self.pad_log)
        self.pad_writer.writerow(("wall_us","state","mode","tag_sample_sim_us","east","north","up",
                                  "radius_m","forward_mps","right_mps","forward_trim","right_trim",
                                  "roll_motion","throttle","actual_ch1","actual_ch2"))
        self.pad_last=0.
        self.last_tag_velocity=None
        self.progress_at=None
        self.pred_log=(Path(args.log).parent/"tag_prediction.csv").open("w",buffering=1,newline="")
        self.pred_writer=csv.writer(self.pred_log)
        self.pred_writer.writerow(("sim_us","exposure_us","camera","x","y","vtag","wtag","forward_est","right_est",
                                  "vx_predicted","vy_predicted","a_pitch","a_roll","stage","pitch_pwm","roll_pwm"))
        self.clock_us=None
        self.clock_rx=None
        self.excite_clock=None
        self.burst_start=None
        self.burst_count=0
        self.burst_block_until=0.
        self.dwell_start=None
        self.dwell_epoch=None
        self.dwell_origin=None
        self.dwell_elapsed=0.
        self.est_rx=None
        self.dwell_last=0.
        d=Path(args.log).parent
        self.dwell_file=(d/"pad_dwell.csv").open("w",buffering=1,newline="")
        self.dwell_log=csv.writer(self.dwell_file)
        self.dwell_log.writerow(("wall_us","sim_us","hold_s","reason","speed_xy","speed_z","pad_radius_m"))
        super().__init__(args)
        self.pad_clock_sub=self.create_subscription(Clock,"/clock",self.on_clock,qos_profile_sensor_data)

    def on_clock(self,msg):
        self.clock_us=msg.clock.sec*1_000_000+msg.clock.nanosec//1000
        self.clock_rx=time.monotonic()

    def on_estimator_flags(self,msg):
        super().on_estimator_flags(msg)
        self.est_rx=time.monotonic()

    def update_dwell(self,now):
        self.dwell_elapsed=0.
        reason=self.feedback(now)
        radius=None
        sample=self.latest_sample
        if not reason and (not sample or now-sample[3]>.2
                           or self.pad_anchor is None or self.pad_epoch!=sample[1]):
            reason="no_current_pad_anchor"
        if not reason:
            radius=math.dist(self.pad_anchor,sample[2][:2])
            if radius>.85:
                reason="outside_pad_hold"
        if not reason and (self.est_rx is None or now-self.est_rx>1.25
             or not all(self.pf_cs.get(k) for k in ("cs_ev_pos","cs_ev_vel","cs_ev_hgt"))):
            reason="fusion_not_current"
        if not reason and (self.clock_rx is None or now-self.clock_rx>.20):
            reason="clock_not_current"
        if not reason and (abs(self.height.vz)>.12 or self.horizontal_speed>.20):
            reason="moving"
        # [FIX 2026-11-28] Freeze (not reset) the dwell across transient
        # estimator/clock staleness. A single stale fusion sample used to
        # zero dwell_start, so the 2.5 s pad-hover gate could never complete
        # during a long POSITION hold whenever est_rx blipped >1.25 s.
        # Position/frame changes still reset it: those are real instability.
        if self.dwell_start is not None and (self.dwell_epoch!=self.xy_epoch
                or math.dist(self.local,self.dwell_origin)>.15 or self.clock_us<self.dwell_start):
            self.dwell_start=None
            self.dwell_elapsed=0.
        if not reason:
            if self.dwell_start is None:
                self.dwell_start=self.clock_us
                self.dwell_origin=self.local
                self.dwell_epoch=self.xy_epoch
            self.dwell_elapsed=(self.clock_us-self.dwell_start)/1e6
        # On transient stall (reason set but no position/frame change) we keep
        # dwell_start and the last elapsed value -> the accumulated stable time
        # is preserved, and resumes growing once fresh feedback returns.
        if now-self.dwell_last>=.10:
            self.dwell_last=now
            self.dwell_log.writerow((time.time_ns()//1000,self.clock_us,self.dwell_elapsed,
                                     reason or "stable",self.horizontal_speed,
                                     self.height.vz if self.height else None,radius))

    def set_state(self,state):
        if state=="OFFBOARD_ARMED":
            if self.dwell_elapsed<2.5:
                return
            self.get_logger().info("Pad hover: %.3fs of continuous valid fusion and low speed" % self.dwell_elapsed)
        super().set_state(state)

    def trim(self,now):
        if self.motion=="paired" and self.state=="TAKEOFF_SETTLE":
            return None
        return super().trim(now)

    def controls(self,now,elapsed):
        obs=self.observe_fused(now)
        vel=obs.get("velocity") if obs else None
        self.ch1=self.ch2=self.ch3=1500
        if not obs or self.clock_rx is None or now-self.clock_rx>.20:
            self.burst_start=None
            return
        if self.excite_clock is None:
            self.excite_clock=self.clock_us
        phase_s=(self.clock_us-self.excite_clock)/1e6
        usable_velocity=vel is not None and all(map(math.isfinite,vel))
        if not usable_velocity:
            vel=(0.,0.,0.)
        e,n,z=(p-o for p,o in zip(obs["xyz"],obs["origin"]))
        c,s=math.cos(obs["yaw"]),math.sin(obs["yaw"])
        v,w=c*vel[0]+s*vel[1],s*vel[0]-c*vel[1]
        x,y=c*e+s*n,s*e-c*n
        radius=math.hypot(e,n)
        thr=motion=0
        if self.motion=="paired":
            # Begin this small ellipse during the takeoff settle, which
            # avoids a stationary keyframe gap immediately after the lift.
            phase_z=2.*math.pi*phase_s/2.3
            target=.83+.18*math.cos(phase_z)
            target_v=-.18*2.*math.pi/2.3*math.sin(phase_z)
            y_ref=.11*math.sin(phase_z)
            y_vel=.11*2.*math.pi/2.3*math.cos(phase_z)
            du=round(cap(-210.*x-195.*v,150.))
            dv=round(cap(210.*(y_ref-y)+195.*(y_vel-w),175.))
            thr=round(cap(405.*(target-z)+260.*(target_v-vel[2]),195.))
            # A complete positive/negative pair, starting only near the
            # center and at low speed, avoids repeated same-direction kicks.
            if self.state=="EXCITE" and elapsed<=5.8:
                if (self.burst_start is None and phase_s>=self.burst_block_until
                        and not self.excite_gate_seen and self.burst_count<2
                        and usable_velocity and radius<.15 and max(abs(v),abs(w))<.23):
                    self.burst_start=phase_s
                    self.burst_count+=1
                    self.burst_block_until=phase_s+1.30
                if self.burst_start is not None:
                    age=phase_s-self.burst_start
                    if age>=.50 or radius>.24 or abs(w)>.54:
                        self.burst_start=None
                    else:
                        motion=self.pair_pwm*(1 if age<.25 else -1)*(1 if self.burst_count%2 else -1)
                        dv=round(cap(dv,38.))
        else:
            du=round(cap(-190.*x-145.*v,135.))
            # Right-positive projection in camera/airframe coordinates.
            # Use the existing qualified Tag velocity. Keep a small
            # rightward centre with stronger damping when moving left.
            dv=round(cap(-190.*y-145.*w,135.))
            amp={"roll":8.,"roll_vertical":7.,"soft_roll":5.,"vertical":0.}[self.motion]
            phase=math.cos(2.*math.pi*phase_s/self.args.excite_fast_period)
            motion=round(amp/self.args.excite_deg_per_us*(1. if phase>=0 else -1.))
            if not usable_velocity or radius>.21 or abs(w)>.40:
                motion=0
            if self.motion=="roll_vertical":
                motion=0
                age=(self.clock_us-obs["exposure_us"])/1e6
                if usable_velocity:
                    self.last_tag_velocity=(obs["camera"],obs["exposure_us"],v,w)
                elif self.last_tag_velocity:
                    cam,t,v0,w0=self.last_tag_velocity
                    if obs["camera"]==cam and 0<obs["exposure_us"]-t<=100_000:
                        usable_velocity=True
                        v,w=v0,w0
                        age+=(obs["exposure_us"]-t)/1e6
                tilt_fresh=self.body_tilt and self.body_att_rx_mono and 0.<=now-self.body_att_rx_mono<.14
                if usable_velocity and 0.<=age<=.235 and tilt_fresh:
                    ax=cap(-9.81*math.tan(self.body_tilt[1]),3.0)
                    ay=cap(9.81*math.tan(self.body_tilt[0]),3.0)
                    lag=min(.30,.115+age)
                    vf=cap(v+lag*.73*ax,1.25)
                    vr=cap(w+lag*.73*ay,1.25)
                    px=x+age*vf
                    py=y+age*vr
                    dv=round(cap(220.*(.13-py)-200.*vr-23.*ay,155.))
                    if py<.025 and vr<0.:
                        dv=max(50,dv)
                    # No rapid reversal after progress. Shape velocity first,
                    # then use measured tilt to back out retained acceleration.
                    omega=2.*math.pi/2.0
                    if self.excite_gate_seen:
                        if self.progress_at is None:
                            self.progress_at=phase_s
                        age_motion=phase_s-self.progress_at
                        target_x=.09*math.sin(omega*age_motion)
                        target_v=.09*omega*math.cos(omega*age_motion)
                    else:
                        target_x=target_v=0.
                    vref=cap(target_v+1.65*(target_x-px),.27)
                    du=round(cap(255.*(vref-vf)-22.*ax,180.))
                    stage="bounded_transfer" if self.excite_gate_seen else "prepare_progress"
                    projected=px+.22*vf
                    if (not self.excite_gate_seen and obs["camera"]=="down"
                            and abs(px)<.22 and abs(vf)<.40 and age<=.16):
                        pitch=225 if phase>=0 else -225
                        if abs(vf)<.13 or pitch*vf<0.:
                            if abs(projected+.07*math.copysign(1.,pitch))<.23:
                                du=max(-225,min(225,du+pitch))
                                stage="fast_pitch"
                    if abs(projected)>.24 or abs(vf)>.43:
                        du=round(cap(-280.*vf-90.*px-22.*ax,215.))
                        stage="brake"
                    if now-self.pad_last>=.06:
                        self.pred_writer.writerow((self.clock_us,obs["exposure_us"],obs["camera"],x,y,v,w,px,py,vf,vr,ax,ay,stage,1500+du,1500+max(-85,min(170,dv))))
                else:
                    dv=round(cap(170.*(.13-y),75.))
                    du=round(cap(-145.*x,65.))
            if self.motion in ("vertical","roll_vertical"):
                phase_z=2.*math.pi*phase_s/2.4
                target=.78+.15*math.sin(phase_z)
                vz=.15*(2.*math.pi/2.4)*math.cos(phase_z)
                thr=round(cap(400.*(target-z)+205.*(vz-vel[2]),185.))
        self.ch1=1500+max(-85,min(170,dv+motion)) if self.motion=="roll_vertical" else 1500+dv+motion
        self.ch2=1500+du
        self.ch3=1500+thr
        if now-self.pad_last>=.06:
            self.pad_last=now
            self.pad_writer.writerow((time.time_ns()//1000,self.state,self.motion,obs["exposure_us"],
                                      e,n,z,radius,v,w,du,dv,motion,
                                      self.ch3,self.ch1,self.ch2))

    def bounded_excite_decision(self,now,elapsed):
        self.controls(now,elapsed)
        # Same Tag-loss, EKF/VIO, tilt/rate, height, freshness and wait gates.
        return super().bounded_excite_decision(now,elapsed)

    def finish_tag_brake(self,now,obs):
        # Stay in PX4 Altitude while braking on the last surveyed position
        # reference. Do not let the standard neutral settle coast into the
        # horizontal FOV edge. Existing INIT_SETTLE time cap is unchanged.
        self.ch1=self.ch2=self.ch3=1500
        _,bad=self.crosscheck(obs,now)
        if bad:
            return self.abort_exit(now,"tag_vio_disagreement_after_fusion")
        if now-self.state_since>=(self.args.init_settle_max or self.args.init_settle):
            return self.abort_exit(now,"tag_brake_did_not_settle_before_original_cap")
        vel=obs.get("velocity") if obs else None
        sample=self.latest_sample
        if not (obs and vel is not None and all(map(math.isfinite,vel))):
            self.brake_since=None
            return
        e,n=(p-o for p,o in zip(obs["xyz"][:2],obs["origin"][:2]))
        c,s=math.cos(obs["yaw"]),math.sin(obs["yaw"])
        fore,right=c*e+s*n,s*e-c*n
        vf,vr=c*vel[0]+s*vel[1],s*vel[0]-c*vel[1]
        dr=round(cap(-190.*right-325.*vr,245.))
        dp=round(cap(-190.*fore-325.*vf,245.))
        self.ch1+=dr
        self.ch2+=dp
        good=(math.hypot(vf,vr)<=.18 and math.hypot(e,n)<=.65
              and sample and now-sample[3]<=.2 and self.pad_epoch==sample[1]
              and self.pad_anchor is not None and self.horizontal_speed<=.20
              and base.ready_is_fresh(self.vio_ready,self.vio_rx_mono,now,self.args.ready_stale_s))
        if good:
            if self.brake_since is None:
                self.brake_since=now
            if now-self.brake_since>=.22:
                self.note("tag_brake_settled",obs,pad=self.pad_anchor,radius=math.hypot(e,n))
                return super().step(now)
        else:
            self.brake_since=None
        if now-self.pad_last>=.06:
            self.pad_last=now
            self.pad_writer.writerow((time.time_ns()//1000,self.state,"tag_brake",obs["exposure_us"],
                                      e,n,obs["xyz"][2]-obs["origin"][2],math.hypot(e,n),vf,vr,
                                      dp,dr,0,self.ch3,self.ch1,self.ch2))

    def step(self,now):
        obs=self.observe_fused(now) if self.tag_origin is not None else None
        if self.state in ("TAKEOFF","TAKEOFF_SETTLE","EXCITE","INIT_SETTLE"):
            if obs and self.tag_disp_xy(obs)>.80:
                return self.abort_exit(now,"pad_tag_radius_exceeds_0p8m")
        elif self.state in ("POSITION","EXIT_CLIMB","OFFBOARD_ARMED"):
            sample=self.latest_sample
            if self.pad_anchor is not None and sample and self.pad_epoch==sample[1] and now-sample[3]<=.2:
                if math.dist(self.pad_anchor,sample[2][:2])>.85:
                    return self.abort_exit(now,"pad_px4_radius_exceeds_0p85m")
        if self.state=="INIT_SETTLE" and self.tag_brake and not (
                self.args.warn_marker and not self.warn_reacted and Path(self.args.warn_marker).exists()):
            return self.finish_tag_brake(now,obs)
        if self.state=="POSITION" and self.clear:
            self.update_dwell(now)
        result=super().step(now)
        if self.motion=="paired" and self.state=="TAKEOFF_SETTLE":
            self.controls(now,max(0.,now-self.state_since))
        return result

    def run(self):
        try:
            super().run()
        finally:
            self.pred_log.close()
            self.pad_log.close()
            self.dwell_file.close()


if __name__=="__main__":
    base.Pilot=PadPilot
    base.main()
