"""SITL handoff: surveyed Tag position with fresh PX4 EV velocity for damping."""
import csv
import importlib.util
import math
from pathlib import Path
import time

exp=Path(__file__).resolve().parents[2]
spec=importlib.util.spec_from_file_location("pad_hold_base",exp/"right_brake/r3/pad.py")
base=importlib.util.module_from_spec(spec)
spec.loader.exec_module(base)

class BrakePilot(base.PadPilot):
    def __init__(self,args):
        self.brake_evidence_file=(Path(args.log).parent/"brake_evidence.csv").open("w",newline="",buffering=1)
        self.brake_evidence=csv.writer(self.brake_evidence_file)
        self.brake_evidence.writerow(("sim_us","tag_capture_us","px4_sample_us","tag_speed_mps","px4_speed_mps",
                                     "radius_m","anchor_valid","flag","roll_pwm","pitch_pwm"))
        self.brake_logged=0.
        super().__init__(args)

    def finish_tag_brake(self,now,obs):
        self.ch1=self.ch2=self.ch3=1500
        _,bad=self.crosscheck(obs,now)
        if bad:
            return self.abort_exit(now,"tag_vio_disagreement_after_fusion")
        if now-self.state_since >= (self.args.init_settle_max or self.args.init_settle):
            return self.abort_exit(now,"tag_brake_did_not_settle_before_original_cap")
        sample=self.latest_sample
        vtag=obs.get("velocity") if obs else None
        vel=(self.local_vx,self.local_vy)
        qualified=bool(sample and now-sample[3]<=.2 and self.local_vel_mono is not None
                       and now-self.local_vel_mono<=.2 and self.height is not None and self.height.v_xy_valid
                       and self.est_rx is not None and now-self.est_rx<=1.25 and self.pf_cs.get("cs_ev_vel")
                       and all(v is not None and math.isfinite(v) for v in vel)
                       and base.base.ready_is_fresh(self.vio_ready,self.vio_rx_mono,now,self.args.ready_stale_s))
        if not (obs and vtag is not None and all(map(math.isfinite,vtag))):
            self.brake_since=None
            return
        e,n=(p-o for p,o in zip(obs["xyz"][:2],obs["origin"][:2]))
        c,s=math.cos(obs["yaw"]),math.sin(obs["yaw"])
        fore,right=c*e+s*n,s*e-c*n
        ftag,rtag=c*vtag[0]+s*vtag[1],s*vtag[0]-c*vtag[1]
        dr=dp=0
        if qualified:
            heading=sample[2][2]
            pc,ps=math.cos(heading),math.sin(heading)
            vf=pc*vel[0]+ps*vel[1]
            vr=-ps*vel[0]+pc*vel[1]
            # Brake at the current Tag location. Only steer back toward the
            # launch point if rising drift is using up the near-field margin.
            kp=75. if math.hypot(e,n)>.40 else 0.
            dp=round(base.cap(-kp*fore-148.*vf,180.))
            dr=round(base.cap(-kp*right-148.*vr,180.))
        self.ch1+=dr
        self.ch2+=dp
        anchor_valid=bool(sample and self.pad_anchor is not None and self.pad_epoch==sample[1])
        good=(qualified and anchor_valid and math.hypot(ftag,rtag)<=.18
              and self.horizontal_speed<=.20 and math.hypot(e,n)<=.65)
        if good:
            if self.brake_since is None:
                self.brake_since=now
            if now-self.brake_since>=.22:
                self.note("tag_brake_settled",obs,pad=self.pad_anchor,radius=math.hypot(e,n))
                return super(base.PadPilot,self).step(now)
        else:
            self.brake_since=None
        if now-self.brake_logged>=.06:
            self.brake_logged=self.pad_last=now
            self.brake_evidence.writerow((self.clock_us,obs["exposure_us"],sample[0] if sample else None,
                                          math.hypot(ftag,rtag),self.horizontal_speed,math.hypot(e,n),
                                          anchor_valid,"settling" if good else "damping" if qualified else "wait_ev",
                                          self.ch1,self.ch2))
            self.pad_writer.writerow((time.time_ns()//1000,self.state,"tag_brake",obs["exposure_us"],
                                      e,n,obs["xyz"][2]-obs["origin"][2],math.hypot(e,n),ftag,rtag,
                                      dp,dr,0,self.ch3,self.ch1,self.ch2))

    def run(self):
        try:
            super().run()
        finally:
            self.brake_evidence_file.close()

if __name__=="__main__":
    base.base.Pilot=BrakePilot
    base.base.main()
