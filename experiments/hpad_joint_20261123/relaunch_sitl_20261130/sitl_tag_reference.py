"""Candidate tag observer. Requalify on a ground-only PX4 attitude reset."""
from pathlib import Path
import runpy
import sys

HERE=Path(__file__).resolve().parent
legacy=runpy.run_path(str(HERE.parent/"kf_motion"/"tag_velocity.py"))
src=legacy["p"]
text=legacy["code"]


def replace(old,new):
    global text
    if text.count(old)!=1:
        raise RuntimeError("tag observer source changed")
    text=text.replace(old,new)


replace("from px4_msgs.msg import VehicleAttitude",
        "from px4_msgs.msg import VehicleAttitude, VehicleLandDetected, VehicleStatus")
replace('        root = "/world/rm27_world/model/Drone-Harrier/link"', '''        self.ever_armed = False
        self.status_stamp = None
        self.landed_stamp = None
        for msg,name,callback in ((VehicleLandDetected,"vehicle_land_detected",self.land_status),
                                  (VehicleStatus,"vehicle_status",self.armed_status)):
            version = getattr(msg,"MESSAGE_VERSION",0)
            self.ros.create_subscription(msg,"/fmu/out/"+name+(f"_v{version}" if version else ""),
                                         callback,QoSProfile(depth=5,reliability=ReliabilityPolicy.BEST_EFFORT))
        root = "/world/rm27_world/model/Drone-Harrier/link"''')
replace("    @staticmethod\n    def us(stamp):", '''    def armed_status(self,m):
        self.ever_armed |= m.arming_state==VehicleStatus.ARMING_STATE_ARMED
        if m.arming_state==VehicleStatus.ARMING_STATE_DISARMED and not m.failsafe:
            self.status_stamp=time.monotonic()
        else:
            self.status_stamp=None

    def land_status(self,m):
        self.landed_stamp=time.monotonic() if m.landed and m.ground_contact and not m.freefall else None

    @staticmethod
    def us(stamp):''')
replace('        if h is None:\n            decision="no_tag"', '''        now=time.monotonic()
        if (h is not None and a is not None and abs(dt)<=20_000 and not down
                and self.epoch is not None and a[2]!=self.epoch and not self.ever_armed
                and self.status_stamp and now-self.status_stamp<2.2
                and self.landed_stamp and now-self.landed_stamp<2.8
                and not (self.dir/"hpad_pairs.json").exists()):
            self.reference=self.align=self.epoch=self.last_output=None
            self.ground.clear()
            self.history.clear()
        if h is None:
            decision="no_tag"''')
if __name__=="__main__":
    sys.path.insert(0,str(src.parent))
    exec(compile(text,str(src),"exec"),{"__name__":"__main__","__file__":str(src)})
