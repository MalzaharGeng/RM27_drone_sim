"""Fail-closed preflight for a 5 m mission after Tag-assisted initialization."""
from collections import deque
import csv
import importlib.util
import math
import os
from pathlib import Path
import statistics
import time

from geometry import forward_line_radius, local_pad_position

exp=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location("tag_first_pilot",exp/"tag_first/pilot.py")
prior=importlib.util.module_from_spec(spec)
spec.loader.exec_module(prior)
base=prior.base

class GuardPilot(prior.TagFirstPilot):
    def __init__(self,args):
        self.bounded_scan=os.environ.get("EXP_PAD_SCAN")=="1"
        self.scan_last_log=0.
        self.damped_tag=os.environ.get("EXP_PAD_DAMPING")=="1"
        self.last_center_tag=None
        self.filtered_center_error=None
        self.history=deque(maxlen=110)
        self.latest_sample=None
        self.capture_candidates=deque(maxlen=7)
        self.last_tag_us=None
        self.pad_anchor=None
        self.pad_epoch=None
        self.decision_key=None
        self.gate_file=Path(args.log).parent/"slam.log"
        self.gate_found=False
        self.audit_file=(Path(args.log).parent/"departure_guard.csv").open("w",newline="",buffering=1)
        self.audit=csv.writer(self.audit_file)
        self.audit.writerow(("wall_us","phase","reason","tag_sim_us","delta_ms","pad_n","pad_e","radius_m"))
        super().__init__(args)

    def on_local_position(self,msg):
        super().on_local_position(msg)
        p=(float(msg.x),float(msg.y),float(msg.heading))
        if not (msg.xy_valid and msg.v_xy_valid and msg.heading_good_for_control
                and all(map(math.isfinite,p)) and msg.timestamp_sample>10**15):
            self.latest_sample=None
            return
        epoch=(int(msg.xy_reset_counter),int(msg.heading_reset_counter))
        t=int(msg.timestamp_sample)
        if self.latest_sample and t<=self.latest_sample[0]:
            return
        rx=time.monotonic()
        self.latest_sample=(t,epoch,p,rx)
        self.history.append(self.latest_sample)

    def observe_fused(self,now):
        # Averaging asynchronous poses under the newer exposure stamp hides
        # the timing difference; use the single most recent qualified pose.
        obs=self.observe(now)
        if obs and self.tag_origin==(tuple(obs["origin"]),obs["epoch"]):
            self.tag_last_fresh_mono=now
            return obs
        return None

    def note(self,reason,tag=None,dt=None,pad=None,radius=None):
        self.audit.writerow((time.time_ns()//1000,self.state,reason,
                             tag["exposure_us"] if tag else "",dt,*(pad or ("","")),radius))

    def update_tag_mean(self,obs,now):
        if not self.damped_tag:
            return super().update_tag_mean(obs,now)
        if not obs:
            return
        t=int(obs["exposure_us"])
        if t==self.last_center_tag:
            return
        error=[o-p for o,p in zip(obs["origin"],obs["xyz"])]
        dt=(t-self.last_center_tag)/1e6 if self.last_center_tag is not None else 0.
        self.last_center_tag=t
        if not 0.<dt<=.30 or self.filtered_center_error is None:
            self.filtered_center_error=error[:2]
        else:
            alpha=1.-math.exp(-dt/.28)
            self.filtered_center_error=[(1.-alpha)*a+alpha*b
                                        for a,b in zip(self.filtered_center_error,error[:2])]
        vel=obs.get("velocity")
        if not vel or not all(map(math.isfinite,vel[:2])):
            vel=(0.,0.)
        # Clamp the feedback vector, not the vehicle estimate. Preserve the
        # existing excitation waveform and the original Tag/flight envelopes.
        # Damping is lower on the forward axis so inertial excitation remains.
        c,d=math.cos(obs["yaw"]),math.sin(obs["yaw"])
        ve,vn=vel[:2]
        forward,right=c*ve+d*vn,d*ve-c*vn
        stop_forward,stop_right=.55*forward,1.0*right
        ee=self.filtered_center_error[0]-(c*stop_forward+d*stop_right)
        en=self.filtered_center_error[1]-(d*stop_forward-c*stop_right)
        scale=min(1.,1.05/max(1e-9,math.hypot(ee,en)))
        self.tag_mean_error=[ee*scale,en*scale,error[2]]

    def bounded_excite_decision(self,now,elapsed):
        if self.bounded_scan:
            obs=self.observe_fused(now)
            if obs and obs.get("velocity") is not None:
                c,s=math.cos(obs["yaw"]),math.sin(obs["yaw"])
                e,n=(p-o for p,o in zip(obs["xyz"][:2],obs["origin"][:2]))
                ve,vn=obs["velocity"][:2]
                body_x,body_y=c*e+s*n,s*e-c*n
                body_vx,body_vy=c*ve+s*vn,s*ve-c*vn
                # Track a short back-and-forth motion around the pad, with
                # gentle lateral damping. Keep the parent fast excitation.
                w=2.*math.pi/3.0
                target=-.10-.18*math.sin(w*elapsed)
                target_v=-.18*w*math.cos(w*elapsed)
                slow_existing=(float(os.environ.get("EXP_EXCITE_PITCH_PHASE_SIGN","1"))
                    *self.args.excite_slow_deg*math.cos(2.*math.pi*elapsed/self.args.excite_slow_period))
                fast=self.ch2-1500-round(slow_existing/self.args.excite_deg_per_us)
                u=round(max(-155.,min(155.,250.*(target-body_x)+145.*(target_v-body_vx))))
                v=round(max(-85.,min(85.,-185.*body_y-145.*body_vy)))
                self.ch1=1500+v
                self.ch2=max(1000,min(2000,1500+fast+u))
                if now-self.scan_last_log>=.10:
                    self.scan_last_log=now
                    self.record(now,"tag_scan_consumed",obs,v,u,1500,1500+fast)
            else:
                # No blind horizontal waveform during a short loss. Parent
                # still enforces its original timeout and movement envelopes.
                self.ch1=self.ch2=1500
        return super().bounded_excite_decision(now,elapsed)

    def tag_vio_mismatch(self,obs,now):
        # Compare estimates only after matching one Tag exposure to a sample
        # in an observed, valid local frame. Never use invalid pre-fusion XY.
        return self.crosscheck(obs,now)

    def crosscheck(self,obs,now):
        sample=self.latest_sample
        if not (obs and obs.get("capture_wall_us") and sample and now-sample[3]<=.2
                and base.ready_is_fresh(self.vio_ready,self.vio_rx_mono,now,self.args.ready_stale_s)):
            self.tag_vio_mismatch_since=None
            return 0.,False
        stamp=int(obs["exposure_us"])
        if stamp==self.last_tag_us:
            return 0.,False
        same=[v for v in self.history if v[1]==sample[1]]
        matched=min(same,key=lambda v:abs(v[0]-obs["capture_wall_us"]),default=None)
        if matched is None or abs(matched[0]-obs["capture_wall_us"])>20_000:
            return 0.,False
        self.last_tag_us=stamp
        pad=local_pad_position(obs,*matched[2])
        dt=(matched[0]-obs["capture_wall_us"])/1000
        self.note("paired",obs,dt,pad)
        if self.pad_anchor is not None and self.pad_epoch==matched[1]:
            diff=math.dist(self.pad_anchor,pad)
            if diff<=self.tag_vio_mismatch_limit:
                self.tag_vio_mismatch_since=None
                return diff,False
            if self.tag_vio_mismatch_since is None:
                self.tag_vio_mismatch_since=now
            self.note("survey_mismatch",obs,dt,pad,diff)
            return diff,now-self.tag_vio_mismatch_since>=1.0
        if self.capture_candidates and self.capture_candidates[-1][1]!=matched[1]:
            self.capture_candidates.clear()
        self.capture_candidates.append((stamp,matched[1],pad))
        active=[c for c in self.capture_candidates if stamp-c[0]<=420_000]
        if len(active)>=3 and active[-1][0]-active[0][0]>=140_000:
            mid=tuple(statistics.median(c[2][i] for c in active) for i in range(2))
            if max(math.dist(c[2],mid) for c in active)<=.10:
                self.pad_anchor,self.pad_epoch=mid,matched[1]
                self.note("survey_pad_anchor",obs,dt,mid)
        return 0.,False

    def set_state(self,state):
        if state=="EXCITE" and self.can_initialize:
            # Tag permission is not the SLAM input-gate acknowledgement.
            if not self.gate_found:
                try:
                    self.gate_found="[TAG_LIFT_GATE] verified_cue_us=" in self.gate_file.read_text(errors="replace")
                except OSError:
                    pass
            if not self.gate_found:
                self.note("vio_input_not_open")
                self.get_logger().error("VIO did not acknowledge opening its input gate; excitation inhibited")
                self.ch1=self.ch2=self.ch3=1500
                state="FAULT"
        if state in ("OFFBOARD_ARMED","NAVIGATE"):
            now=time.monotonic()
            # Keep RC selector in Position on any pre-acquisition failure.
            sample=self.latest_sample
            radius=None
            if (self.pad_anchor is not None and sample and self.pad_epoch==sample[1]
                    and now-sample[3]<=.2):
                radius=forward_line_radius(self.pad_anchor,sample[2][:2],sample[2][2])
            if radius is None or radius>8.25:
                why="no_valid_survey_to_px4_anchor" if radius is None else "line_exceeds_survey_range_budget"
                self.note(why,pad=self.pad_anchor,radius=radius)
                self.get_logger().error("Offboard inhibited: "+why)
                self.slot=self.args.slot_position
                self.ch1=self.ch2=self.ch3=1500
                state="FAULT"
            else:
                self.note("line_range_verified",pad=self.pad_anchor,radius=radius)
        return super().set_state(state)

    def step(self,now):
        if self.state in ("INIT_SETTLE","POSITION","EXIT_CLIMB"):
            _,bad=self.crosscheck(self.observe_fused(now),now)
            if bad:
                return self.abort_exit(now,"tag_vio_disagreement_after_fusion")
        return super().step(now)

    def run(self):
        try:
            super().run()
        finally:
            self.audit_file.close()


if __name__=="__main__":
    base.Pilot=GuardPilot
    base.main()
