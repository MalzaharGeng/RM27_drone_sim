"""SITL-only departure interlock on top of the existing Tag initialization pilot."""
import csv
import math
from pathlib import Path
import sys
import time

exp=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(exp/"tag_bootstrap"))
# The caller also has a pilot.py; import the bootstrap under a distinct name.
import importlib.util
spec=importlib.util.spec_from_file_location("tag_bootstrap_pilot",exp/"tag_bootstrap/pilot.py")
bootstrap=importlib.util.module_from_spec(spec)
spec.loader.exec_module(bootstrap)
base=bootstrap.base
from takeoff_altitude_policy import sample_rejection

CLIMB_M=1.65
LOWER_M=1.56
UPPER_M=1.92

class ExitPilot(bootstrap.TagPilot):
    def __init__(self,args):
        self.local=None
        self.xy_epoch=None
        self.climb_ref=None
        self.clear=False
        self.settle_since=None
        self.logged=0.
        directory=Path(args.log).parent
        self.trace=(directory/"exit_climb.csv").open("w",newline="",buffering=1)
        self.climb_writer=csv.writer(self.trace)
        self.climb_writer.writerow(("wall_us","phase","reason","sample_us","x","y","z","vz","rise_m","xy_shift_m","throttle_pwm"))
        super().__init__(args)

    def trim(self,now):
        if self.state != "TAKEOFF":
            return super().trim(now)
        obs=self.observe(now)
        if (obs is None or obs["camera"]!="front" or obs["velocity"] is None
                or self.tag_origin!=(tuple(obs["origin"]),obs["epoch"])):
            return super().trim(now)
        rise=obs["xyz"][2]-obs["origin"][2]
        if not .020 <= rise <= .19 or obs["velocity"][2] < .03:
            return super().trim(now)
        # The front tag is still in both images before the down tag comes into
        # view. Brake positive horizontal drift as soon as observed ascent is
        # clear, while the same stationary tag origin remains the target.
        ex,ey=(165.*(o-p)-203.*v for o,p,v in
               zip(obs["origin"][:2],obs["xyz"][:2],obs["velocity"][:2]))
        c,s=math.cos(obs["yaw"]),math.sin(obs["yaw"])
        forward,right=ex*c+ey*s,ex*s-ey*c
        scale=85./max(85.,math.hypot(forward,right))
        dr,dp=round(right*scale),round(forward*scale)
        return (obs,dr,dp) if dr or dp else None

    def on_local_position(self, msg):
        super().on_local_position(msg)
        self.local=(float(msg.x),float(msg.y))
        self.xy_epoch=(int(msg.xy_reset_counter),int(msg.vxy_reset_counter),
                      int(msg.z_reset_counter),int(msg.vz_reset_counter),
                      int(msg.heading_reset_counter))

    def log_climb(self,now,reason,rise=None,shift=None,force=False):
        if force or now-self.logged>=.08:
            self.logged=now
            h=self.height
            self.climb_writer.writerow((time.time_ns()//1000,self.state,reason,h.sample_us if h else None,
                                 *(self.local or ("","")),h.z if h else None,h.vz if h else None,
                                 rise,shift,self.ch3))

    def feedback(self,now):
        h=self.height
        if not self.armed or self.nav is None or (self.nav>>16)&0xff !=3:
            return "not_in_px4_position"
        reason=sample_rejection(h,now)
        if reason:
            return "height_"+reason
        if (not h.xy_valid or not h.v_xy_valid or self.local is None
                or not all(map(math.isfinite,self.local))
                or not math.isfinite(self.horizontal_speed)):
            return "horizontal_feedback_invalid"
        if not base.ready_is_fresh(self.vio_ready,self.vio_rx_mono,now,self.args.ready_stale_s):
            return "vio_not_ready"
        if self.climb_ref and self.xy_epoch!=self.climb_ref[3]:
            return "estimator_frame_changed"
        return None

    def abort_exit(self,now,reason,rise=None,shift=None):
        self.ch1=self.ch2=self.ch3=1500
        self.clear=False
        self.log_climb(now,reason,rise,shift,force=True)
        self.get_logger().error("Hangar departure inhibited: "+reason)
        self.set_state("FAULT")

    def step(self,now):
        if self.args.warn_marker and not self.warn_reacted and Path(self.args.warn_marker).exists():
            # Retain the original independent supervisor warning handling.
            return super().step(now)
        if (self.state=="POSITION" and self.clear) or self.state=="OFFBOARD_ARMED":
            why=self.feedback(now)
            if why or not self.clear:
                return self.abort_exit(now,why or "clearance_not_verified")
            rise=self.climb_ref[2]-self.height.z
            shift=math.dist(self.climb_ref[:2],self.local)
            if not LOWER_M <= rise <= UPPER_M or shift>base.HOME_DEADZONE_M:
                return self.abort_exit(now,"clearance_not_current_at_offboard_selector",rise,shift)
        if self.state=="POSITION" and not self.clear:
            super().step(now)
            if self.state!="POSITION" or not self.position_hold_anchor:
                return
            if (self.feedback(now) is None and self.horizontal_speed<=.2 and abs(self.height.vz)<=.15):
                self.climb_ref=(*self.local,self.height.z,self.xy_epoch)
                self.settle_since=None
                self.set_state("EXIT_CLIMB")
                self.log_climb(now,"climb_start",0.,0.,force=True)
                self.get_logger().info("PX4 Position hover confirmed; climbing 1.65 m before NAVIGATE")
            return
        if self.state!="EXIT_CLIMB":
            return super().step(now)

        why=self.feedback(now)
        if why:
            return self.abort_exit(now,why)
        h=self.height
        x,y,z,_=self.climb_ref
        rise=z-h.z
        shift=math.dist((x,y),self.local)
        if shift>base.HOME_DEADZONE_M or rise<-.18 or rise>UPPER_M or now-self.state_since>16.:
            return self.abort_exit(now,"climb_envelope",rise,shift)

        self.ch1=self.ch2=self.ch3=1500
        left=CLIMB_M-rise
        if left>.10:
            self.ch3=1730 if left>.38 else 1640
        settled=(LOWER_M<=rise<=UPPER_M and abs(h.vz)<=.12
                 and self.horizontal_speed<=.2 and self.ch3==1500)
        if not settled:
            self.settle_since=None
        elif self.settle_since is None:
            self.settle_since=now
        self.log_climb(now,"settling" if settled else "climbing",rise,shift)
        if self.settle_since is not None and now-self.settle_since>=.65:
            self.clear=True
            self.position_hold_anchor=False
            self.position_confirmed_at=None
            self.log_climb(now,"departure_clear",rise,shift,force=True)
            self.get_logger().info("Hangar departure clearance verified on VIO: rise %.3f m, XY drift %.3f m" % (rise,shift))
            # Re-enter the original Position hold/Offboard authorization path.
            # Tag handoff occurred earlier and is not emitted a second time.
            base.Pilot.set_state(self,"POSITION")

    def run(self):
        try:
            super().run()
        finally:
            self.trace.close()

if __name__=="__main__":
    base.Pilot=ExitPilot
    base.main()
