"""Test earlier physical lift and continuous vertical motion, without gate changes."""
import csv
import importlib.util
import math
import os
from pathlib import Path
import time

exp=Path(__file__).resolve().parents[2]
s=importlib.util.spec_from_file_location("ev_velocity_brake",exp/"right_brake/r3/brake.py")
mod=importlib.util.module_from_spec(s)
s.loader.exec_module(mod)
Pad=mod.BrakePilot

class LiftPilot(Pad):
    def __init__(self,args):
        self.lift_pwm=int(os.environ.get("HAR_LIFT_PWM","1850"))
        if not 1750<=self.lift_pwm<=1860:
            raise ValueError("bounded H-pad launch input")
        self.early_wave=os.environ.get("HAR_EARLY_VERTICAL","1")=="1"
        self.wave_start=None
        self.last_lift_log=0.
        self.lift_evidence_file=(Path(args.log).parent/"lift_input.csv").open("w",newline="",buffering=1)
        self.lift_evidence_writer=csv.writer(self.lift_evidence_file)
        self.lift_evidence_writer.writerow(("wall_us","sim_us","state","mode","tag_us","tag_z_rise","tag_vz","pwm"))
        super().__init__(args)

    def step(self,now):
        super().step(now)
        if self.state not in ("TAKEOFF","TAKEOFF_SETTLE"):
            return
        obs=self.observe_fused(now) if self.tag_origin else None
        vel=obs.get("velocity") if obs else None
        rise=obs["xyz"][2]-obs["origin"][2] if obs else None
        mode="baseline"
        if self.state=="TAKEOFF" and self.ch3==1750:
            # Same original takeoff policy has accepted the height sample.
            # Only the commanded stick amplitude changes; return to the
            # baseline amplitude before reaching the confirmed altitude.
            self.ch3=self.lift_pwm if rise is None or rise<=.36 else round(
                1750.+(self.lift_pwm-1750.)*max(0.,min(1.,(.56-rise)/.20)))
            mode="lift"
        if (self.early_wave and self.state=="TAKEOFF_SETTLE" and self.armed and self.can_initialize
                and obs and self.tag_disp_xy(obs)<=.32 and vel is not None and all(map(math.isfinite,vel))
                and .55<=rise<=1.15 and self.clock_rx is not None and now-self.clock_rx<=.20):
            # PX4 keeps its Altitude loop and the same XY Tag feedback.
            # Start near the top of the small vertical wave so that lowering
            # the stick does not fight the initial takeoff acceleration.
            if self.wave_start is None:
                self.wave_start=self.clock_us
            t=(self.clock_us-self.wave_start)/1e6
            w=2.*math.pi/2.5
            target=.83+.15*math.cos(w*t)
            target_v=-.15*w*math.sin(w*t)
            self.ch3=1500+round(mod.base.cap(400.*(target-rise)+205.*(target_v-vel[2]),190.))
            mode="settle_vertical"
        if now-self.last_lift_log>=.06:
            self.last_lift_log=now
            self.lift_evidence_writer.writerow((time.time_ns()//1000,self.clock_us,self.state,mode,
                                 obs["exposure_us"] if obs else None,rise,vel[2] if vel is not None else None,self.ch3))

    def run(self):
        try:
            super().run()
        finally:
            self.lift_evidence_file.close()

if __name__=="__main__":
    mod.base.base.Pilot=LiftPilot
    mod.base.base.main()
