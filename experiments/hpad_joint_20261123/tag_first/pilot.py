"""Tag-first takeoff cue for the isolated native SLAM input gate."""
import csv
import importlib.util
import math
import os
from pathlib import Path
import time

exp=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location("hangar_exit_pilot",exp/"hangar_exit/pilot.py")
departure=importlib.util.module_from_spec(spec)
spec.loader.exec_module(departure)
base=departure.base

class TagFirstPilot(departure.ExitPilot):
    def __init__(self,args):
        self.cue=Path(os.environ["EXP_LIFT_TAG_CUE"])
        if self.cue.parent != Path(args.log).resolve().parent or self.cue.exists():
            raise ValueError("Tag lift cue must be a new file scoped to this SITL run")
        self.prev_down=None
        self.can_initialize=False
        f=self.cue.parent/"tag_lift_gate.csv"
        self.gate_log=f.open("w",newline="",buffering=1)
        self.gate=csv.writer(self.gate_log)
        self.gate.writerow(("wall_us","exposure_us","sequence","rise_m","horizontal_m","relative_up_speed_mps","reason"))
        super().__init__(args)

    def check_lift(self,now):
        obs=self.observe(now)
        if not obs or obs["camera"]!="down" or self.tag_origin!=(tuple(obs["origin"]),obs["epoch"]):
            return
        t=int(obs["exposure_us"])
        if self.prev_down and t <= self.prev_down[0]:
            return
        p,home=obs["xyz"],obs["origin"]
        if not all(math.isfinite(v) for v in (*p,*home)):
            return
        rise=p[2]-home[2]
        dist=math.dist(p[:2],home[:2])
        prev=self.prev_down
        self.prev_down=(t,rise,dist)
        if prev is None or not 0 < t-prev[0] <= 240_000:
            return
        vz=(rise-prev[1])*1e6/(t-prev[0])
        # Both observations are from IPPE, qualified by a matching PX4
        # exposure-time attitude, and use the stereo tag's surveyed datum.
        # Confirm a real lift before allowing even one stereo frame to SLAM.
        if not self.can_initialize:
            if not (.23<=prev[1]<=.90 and .25<=rise<=.95 and
                    max(prev[2],dist)<=.38 and .025<=vz<=1.30):
                return
            self.can_initialize=True
            self.record(now,"enable_vio_after_tag_lift",obs)
            self.get_logger().info(f"Tag-confirmed lift {rise:.3f} m from stationary datum; releasing SLAM input")
        if rise>.98 or dist>.45:
            return
        # Write an atomic permit renewed only by a new qualified capture.
        t0=time.monotonic_ns()//1000
        temp=self.cue.with_suffix(".tmp")
        temp.write_text(f"{t} {t0}\n")
        os.replace(temp,self.cue)
        self.gate.writerow((time.time_ns()//1000,t,2,rise,dist,vz,"permit"))

    def step(self,now):
        if self.state in ("TAKEOFF","TAKEOFF_SETTLE","EXCITE"):
            self.check_lift(now)
        return super().step(now)

    def set_state(self,state):
        if state=="EXCITE" and not self.can_initialize:
            self.get_logger().error("Down tag did not confirm vertical lift; disabling excitation and mission")
            self.ch1=self.ch2=self.ch3=1500
            state="FAULT"
        return super().set_state(state)

    def run(self):
        try:
            super().run()
        finally:
            self.gate_log.close()

if __name__=="__main__":
    base.Pilot=TagFirstPilot
    base.main()
