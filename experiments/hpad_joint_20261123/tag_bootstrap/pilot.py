"""Opt-in SITL bootstrap that consumes AprilTag position before VIO handoff."""
import csv
import json
import math
import os
from pathlib import Path
import sys
import time

exp = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(exp/"forward_view"))
import forward_bootstrap as base

def _clamp(value, lo, hi):
    return max(lo, min(hi, value))


def fuse_tag_observations(front, down):
    """Fuse simultaneous front/down tag observations in survey ENU."""
    obs = front or down
    if not obs:
        return None
    fused = dict(obs)
    if front and down:
        fused["camera"] = "fused"
        fused["exposure_us"] = max(front["exposure_us"], down["exposure_us"])
        fused["rx_mono_us"] = max(front["rx_mono_us"], down["rx_mono_us"])
        fv = front.get("velocity") or (0., 0., 0.)
        dv = down.get("velocity") or (0., 0., 0.)
        fused["xyz"] = [(a+b)/2. for a,b in zip(front["xyz"], down["xyz"])]
        fused["velocity"] = [(a+b)/2. for a,b in zip(fv, dv)]
        c = sum(math.cos(o["yaw"]) for o in (front, down))
        s = sum(math.sin(o["yaw"]) for o in (front, down))
        fused["yaw"] = math.atan2(s, c)
    return fused


def bounded_trim(obs):
    """Survey ENU -> body-relative ALTCTL PWM; diagnostic, bounded."""
    e=[o-p for o,p in zip(obs["origin"],obs["xyz"])]
    v=obs["velocity"] or (0.,0.,0.)
    if not .15 <= -e[2] <= 1.8 or math.hypot(*e[:2]) > 1.2:
        return 0,0
    ex,ey=(112.*a-105.*b for a,b in zip(e[:2],v[:2]))
    c,s=math.cos(obs["yaw"]),math.sin(obs["yaw"])
    # ENU yaw counterclockwise; right axis in the survey plane is (s,-c).
    forward,right=ex*c+ey*s,ex*s-ey*c
    norm=math.hypot(forward,right)
    scale=min(1.,85./norm) if norm else 1.
    return round(right*scale),round(forward*scale)


def lowfreq_trim(obs,mean_error,gain):
    """Correct only the low-frequency mean position error; keep the sines."""
    if not obs or mean_error is None:
        return 0,0
    if not .15 <= -mean_error[2] <= 1.8 or math.hypot(*mean_error[:2]) > 1.2:
        return 0,0
    ex,ey=(gain*mean_error[0],gain*mean_error[1])
    c,s=math.cos(obs["yaw"]),math.sin(obs["yaw"])
    forward,right=ex*c+ey*s,ex*s-ey*c
    norm=math.hypot(forward,right)
    scale=min(1.,85./norm) if norm else 1.
    return round(right*scale),round(forward*scale)

class TagPilot(base.Pilot):
    def __init__(self,args):
        d=Path(args.log).parent
        self.tag_path=d/"tag_pose.json"
        self.tag_file=(d/"tag_consumed.csv").open("w",newline="",buffering=1)
        self.tag_log=csv.writer(self.tag_file)
        self.tag_log.writerow(("wall_us","mono_us","phase","action","exposure_us","observation_age_ms",
                               "camera","survey_east","survey_north","survey_up","delta_ch1","delta_ch2",
                               "base_ch1","base_ch2","sent_ch1","sent_ch2"))
        self.tag_origin=None
        self.tag_key=None
        self.last_poll=0.
        self.obs=None
        self.trim_candidate=None
        # [EXP-TAG-CENTER] Experimental tag/VIO excitation centering. All
        # limits are env-overridable; defaults preserve the original gates.
        self.tag_obs_recent={}
        self.tag_last_fresh_mono=None
        self.tag_lost_s=float(os.environ.get("EXP_TAG_LOST_S", "1.0"))
        self.tag_disp_limit_m=float(os.environ.get("EXP_TAG_DISP_LIMIT_M", "0.8"))
        self.vio_center_gain=float(os.environ.get("EXP_VIO_CENTER_GAIN", "70"))
        self.vio_center_damp=float(os.environ.get("EXP_VIO_CENTER_DAMP", "18"))
        self.tag_mean_error=None
        self.tag_mean_tau=float(os.environ.get("EXP_TAG_MEAN_TAU_S", "1.5"))
        self.tag_mean_gain=float(os.environ.get("EXP_TAG_MEAN_GAIN", "70"))
        self.tag_mean_last=None
        self.tag_vio_mismatch_limit=float(os.environ.get("EXP_TAG_VIO_MISMATCH_M", "1.0"))
        self.tag_vio_mismatch_since=None
        self.vio_ready_since=None
        self.vio_primary=False
        self.vio_ref=None
        self.local_vx=self.local_vy=None
        self.local_vel_mono=None
        super().__init__(args)

    def observe(self,now):
        if now-self.last_poll>=.019:
            self.last_poll=now
            try:
                self.obs=json.loads(self.tag_path.read_text())
            except (OSError,ValueError):
                self.obs=None
        obs=self.obs
        if not obs or obs["frame"]!="hpad_survey_ENU":
            return None
        age=now*1e6-obs["rx_mono_us"]
        if not 0 <= age <= 180_000:
            return None
        return obs

    def observe_fused(self,now):
        """Fresh front/down tag observations, fused when both are available."""
        one=self.observe(now)
        if (one and self.tag_origin
                and tuple(one["origin"])==self.tag_origin[0]
                and one["epoch"]==self.tag_origin[1]):
            self.tag_obs_recent[one["camera"]]=one
        keep={}
        for cam,o in self.tag_obs_recent.items():
            age=now*1e6-o["rx_mono_us"]
            if (0 <= age <= 180_000 and self.tag_origin
                    and tuple(o["origin"])==self.tag_origin[0]
                    and o["epoch"]==self.tag_origin[1]):
                keep[cam]=o
        self.tag_obs_recent=keep
        fused=fuse_tag_observations(keep.get("front"),keep.get("down"))
        if fused:
            self.tag_last_fresh_mono=now
        return fused

    def tag_disp_xy(self,obs):
        if not obs or not obs.get("xyz") or not obs.get("origin"):
            return None
        return math.hypot(obs["origin"][0]-obs["xyz"][0],
                          obs["origin"][1]-obs["xyz"][1])

    def update_tag_mean(self,obs,now):
        if not obs or not obs.get("xyz") or not obs.get("origin"):
            return
        e=[o-p for o,p in zip(obs["origin"],obs["xyz"])]
        if self.tag_mean_error is None:
            self.tag_mean_error=e
            self.tag_mean_last=now
            return
        dt=max(0.,min(1.,now-self.tag_mean_last))
        self.tag_mean_last=now
        a=min(1.,dt/max(.1,self.tag_mean_tau))
        self.tag_mean_error=[(1-a)*old+a*new for old,new in zip(self.tag_mean_error,e)]

    def tag_vio_mismatch(self,obs,now):
        if not obs or self.hx is None or self.hy is None or self.excite_ref is None:
            self.tag_vio_mismatch_since=None
            return 0.,False
        tag=self.tag_disp_xy(obs) or 0.
        local=math.hypot(self.hx-self.excite_ref[0],self.hy-self.excite_ref[1])
        diff=abs(tag-local)
        if diff<=self.tag_vio_mismatch_limit:
            self.tag_vio_mismatch_since=None
            return diff,False
        if self.tag_vio_mismatch_since is None:
            self.tag_vio_mismatch_since=now
        return diff,(now-self.tag_vio_mismatch_since>=1.0)

    def on_local_position(self,msg):
        try:
            self.local_vx=float(msg.vx)
            self.local_vy=float(msg.vy)
            self.local_vel_mono=time.monotonic()
        except (AttributeError,TypeError,ValueError):
            pass
        return super().on_local_position(msg)

    def update_vio_primary(self,now):
        fresh=(self.vio_ready and self.vio_rx_mono is not None
               and now-self.vio_rx_mono<=self.args.excite_feedback_stale_s
               and self.height is not None and self.height.xy_valid
               and self.height.v_xy_valid and self.hx is not None
               and self.hy is not None and math.isfinite(self.hx)
               and math.isfinite(self.hy))
        if fresh:
            if self.vio_ready_since is None:
                self.vio_ready_since=now
            if (not self.vio_primary
                    and now-self.vio_ready_since>=0.4):
                self.vio_primary=True
                self.vio_ref=(self.hx,self.hy)
                self.record(now,"vio_primary_engaged",None)
        else:
            self.vio_ready_since=None
        return fresh

    def vio_center_correction(self,now):
        if (not self.vio_primary or self.vio_ref is None
                or self.hx is None or self.hy is None):
            return 0,0
        en=self.vio_ref[0]-self.hx
        ee=self.vio_ref[1]-self.hy
        vx=self.local_vx if (self.local_vx is not None and self.local_vel_mono
                             and now-self.local_vel_mono<=.3) else 0.
        vy=self.local_vy if (self.local_vy is not None and self.local_vel_mono
                             and now-self.local_vel_mono<=.3) else 0.
        cn=self.vio_center_gain*en-self.vio_center_damp*vx
        ce=self.vio_center_gain*ee-self.vio_center_damp*vy
        yaw=getattr(self,"yaw",None)
        if yaw is None or not math.isfinite(yaw):
            yaw=0.
        forward=cn*math.cos(yaw)+ce*math.sin(yaw)
        right=-cn*math.sin(yaw)+ce*math.cos(yaw)
        return (_clamp(round(right),-85,85),
                _clamp(round(forward),-85,85))

    def record(self,now,action,obs,dr=0,dp=0,r=None,p=None):
        fields=(obs["exposure_us"],round((now*1e6-obs["rx_mono_us"])/1e3,2),
                obs["camera"],*obs["xyz"]) if obs else [""]*6
        self.tag_log.writerow((time.time_ns()//1000,int(now*1e6),self.state,action,*fields,dr,dp,r,p,
                              (r+dr if r is not None else None),(p+dp if p is not None else None)))

    def set_state(self,state):
        if state=="ARM":
            now=time.monotonic()
            obs=self.observe(now)
            if (obs is None or obs["camera"]!="front" or obs["velocity"] is None
                    or math.hypot(*obs["velocity"][:2])>.08
                    or math.dist(obs["origin"],obs["xyz"])>.025):
                self.ch5=1000
                self.record(now,"refuse_arming_no_fresh_stationary_tag",obs)
                self.get_logger().error("Tag startup: no fresh stationary stereo reference; refusing arm")
                state="FAULT"
            else:
                self.tag_origin=(tuple(obs["origin"]),obs["epoch"])
                self.record(now,"initial_anchor_consumed",obs)
                self.get_logger().info("Tag startup: stereo ID 1 reference accepted in survey ENU")
        if state=="POSITION":
            self.record(time.monotonic(),"release_tag_control_to_px4_vio",None)
        super().set_state(state)

    def trim(self,now):
        obs=self.observe(now)
        if not obs or self.tag_origin!=(tuple(obs["origin"]),obs["epoch"]):
            return None
        if (self.vio_ready and self.height is not None and self.height.xy_valid and self.height.v_xy_valid
                and base.ready_is_fresh(self.vio_ready,self.vio_rx_mono,now)):
            return None
        dr,dp=bounded_trim(obs)
        if dr or dp:
            return obs,dr,dp
        return None

    def bounded_excite_decision(self,now,elapsed):
        # [EXP-TAG-CENTER] Tag is the primary position reference until VIO is
        # fresh and stable, then VIO/PX4 local position takes over. Both are
        # ordinary sensor feedback; Gazebo truth is never read here.
        self.trim_candidate=None
        obs=self.observe_fused(now)
        self.update_tag_mean(obs,now)
        disp=self.tag_disp_xy(obs)
        mismatch,bad=self.tag_vio_mismatch(obs,now)
        if bad:
            self.record(now,"tag_vio_mismatch_stop",obs)
            return self._excite_stop(
                "tag_vio_mismatch(%.2f>%.2f)"%(mismatch,self.tag_vio_mismatch_limit),
                now,elapsed,True)
        if obs and disp is not None and disp>self.tag_disp_limit_m:
            self.record(now,"tag_envelope_stop",obs)
            return self._excite_stop(
                "envelope:tag_disp_xy(%.2f>%.2f)"%(disp,self.tag_disp_limit_m),
                now,elapsed,True)
        if (not obs and self.tag_last_fresh_mono is not None
                and now-self.tag_last_fresh_mono>self.tag_lost_s):
            gap=now-self.tag_last_fresh_mono
            self.record(now,"tag_lost_stop",None)
            return self._excite_stop(
                "tag_lost(%.2f>%.2f)"%(gap,self.tag_lost_s),now,elapsed,True)
        if not obs and elapsed>2.0 and self.tag_last_fresh_mono is None:
            self.record(now,"tag_unavailable_stop",None)
            return self._excite_stop("tag_unavailable",now,elapsed,True)
        vio_fresh=self.update_vio_primary(now)
        if self.vio_primary and not vio_fresh:
            self.record(now,"vio_primary_lost",None)
            return self._excite_stop("vio_primary_lost",now,elapsed,True)
        dr=dp=0
        source="none"
        if self.vio_primary:
            dr,dp=self.vio_center_correction(now)
            source="vio_px4"
        elif obs:
            dr,dp=lowfreq_trim(obs,self.tag_mean_error,self.tag_mean_gain)
            source=obs.get("camera","tag")+"_mean"
        dr=_clamp(dr,-85,85)
        dp=_clamp(dp,-85,85)
        r,p=self.ch1,self.ch2
        self.ch1=_clamp(r+dr,1000,2000)
        self.ch2=_clamp(p+dp,1000,2000)
        result=super().bounded_excite_decision(now,elapsed)
        if not any(result) and (dr or dp):
            self.trim_candidate=(obs,dr,dp,r,p,source,disp)
        return result

    def send_rc(self,now):
        if now-self.last_send < .02:
            return
        trim=None
        if self.state in ("TAKEOFF","TAKEOFF_SETTLE"):
            a=self.trim(now)
            if a:
                trim=(*a,self.ch1,self.ch2)
        elif self.state=="EXCITE":
            trim=self.trim_candidate
        if trim and len(trim)>=7:
            obs,dr,dp,r,p,source,disp=trim
            if source=="vio_px4":
                age_ok=True
                tag_key=(self.state,source,int(now*2.))  # log VIO every 0.5 s
            else:
                age_ok=(obs is not None
                        and now*1e6-obs["rx_mono_us"]<=180_000)
                tag_key=(self.state,source,
                         obs["exposure_us"] if obs else "none")
            if age_ok:
                old1,old2=self.ch1,self.ch2
                self.ch1,self.ch2=_clamp(r+dr,1000,2000),_clamp(p+dp,1000,2000)
                if tag_key!=self.tag_key:
                    action=("vio_center_consumed" if source=="vio_px4"
                            else "tag_center_consumed")
                    self.record(now,action,obs,dr,dp,r,p)
                    self.tag_key=tag_key
                try:
                    super().send_rc(now)
                finally:
                    self.ch1,self.ch2=old1,old2
                return
        if trim and len(trim)==5:
            obs,dr,dp,r,p=trim
            if obs is not None and now*1e6-obs["rx_mono_us"]<=180_000:
                tag_key=(self.state,obs["exposure_us"])
                old1,old2=self.ch1,self.ch2
                self.ch1,self.ch2=_clamp(r+dr,1000,2000),_clamp(p+dp,1000,2000)
                if tag_key!=self.tag_key:
                    self.record(now,"flight_trim_consumed",obs,dr,dp,r,p)
                    self.tag_key=tag_key
                try:
                    super().send_rc(now)
                finally:
                    self.ch1,self.ch2=old1,old2
                return
        super().send_rc(now)

    def run(self):
        try:
            super().run()
        finally:
            self.tag_file.close()

if __name__=="__main__":
    base.Pilot=TagPilot
    base.main()
