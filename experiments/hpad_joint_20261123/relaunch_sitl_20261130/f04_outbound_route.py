"""Static, survey-locked route and motion limits for the private f04 SITL."""
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path

from hpad_frame import finite_point


@dataclass(frozen=True)
class Leg:
    start: tuple
    end: tuple
    limit: float
    vertical_limit: float

    def error(self, p):
        d=tuple(b-a for a,b in zip(self.start,self.end))
        length2=sum(x*x for x in d)
        frac=max(0.,min(1.,sum((x-a)*v for x,a,v in zip(p,self.start,d))/length2)) if length2 else 0.
        c=tuple(a+frac*v for a,v in zip(self.start,d))
        return math.dist(p[:2],c[:2]),abs(p[2]-c[2])

    def contains(self,p):
        xy,z=self.error(p)
        return xy<=self.limit and z<=self.vertical_limit


@dataclass(frozen=True)
class Route:
    entry: tuple
    legs: tuple
    plate: tuple
    hover: tuple
    retreat: Leg
    touchdown_z: float
    xy_speed: float
    z_speed: float
    accel: float
    distance: float
    dwell: float

    @classmethod
    def read(cls,path,run_dir=None):
        raw=Path(path).read_bytes()
        info=json.loads(raw)
        if info.get("profile")!="f04_low_diagonal" or info.get("verified") is not True:
            raise ValueError("verified f04 diagonal route required")
        root=Path(__file__).resolve().parent
        geometry=json.loads((root/"evidence/direct_f04_geometry_01/clearance.json").read_text())["sha256"]
        if info["hashes"]!=geometry:
            raise ValueError("route does not cover the frozen f04 scene and vehicle")
        for name,expected in geometry.items():
            with open(name,"rb") as f:
                if hashlib.file_digest(f,"sha256").hexdigest()!=expected:
                    raise ValueError("route asset changed: "+name)
        entry=finite_point(info["start_center_enu"])
        plate=finite_point(info["plate_center_enu"])
        hover=finite_point(info["hover_enu"])
        retreat=finite_point(info["landing_hover_enu"])
        vel,climb,accel=map(float,(info["cruise_xy_m_s"],info["cruise_z_m_s"],info["max_accel_m_s2"]))
        dist,dwell=map(float,(info["board_distance_max_m"],info["board_dwell_s"]))
        ground=float(info["landing_body_z_m"])
        if not (dist==.70 and dwell==5. and math.dist(plate,hover)<=dist-.10 and
                0.<vel<=.46 and 0.<climb<=.29 and 0.<accel<=.40 and .30<=ground<=.39):
            raise ValueError("invalid f04 route limits")
        start=entry
        legs=[]
        for row in info["ordered_mission"]:
            end=finite_point(row["enu"])
            margin=float(row["tracking_margin_m"])
            vertical=float(row["vertical_sweep_m"])
            if not (.16<=vertical<=.26 and .18<=margin<=.32 and 1.35<=end[2]<=2.75 and math.dist(start,end)>.05):
                raise ValueError("invalid diagonal leg or collision envelope")
            # Reserve clearance for the airframe, tilt and survey error.
            legs.append(Leg(start,end,margin-.085,vertical-.075))
            start=end
        if not legs or start!=hover:
            raise ValueError("route must finish at the certified board hover")
        margin=float(info["retreat_tracking_margin_m"])
        if not (.16<=margin<=.30 and retreat[2]==hover[2]):
            raise ValueError("invalid certified retreat")
        result=cls(entry,tuple(legs),plate,hover,Leg(hover,retreat,margin-.085,.16-.07),
                   ground,vel,climb,accel,dist,dwell)
        if run_dir is not None:
            with (run_dir/"outbound_route.json").open("xb") as f:
                f.write(raw)
            (run_dir/"outbound_route.sha256").write_text(hashlib.sha256(raw).hexdigest()+"  outbound_route.json\n")
        return result

    def advance(self,goal,end,speed,dt,*,slow=False):
        delta=tuple(a-b for a,b in zip(end,goal))
        d=math.hypot(*delta)
        if d<=1e-9:
            return end,(0.,0.,0.),0.
        u=tuple(x/d for x in delta)
        cap=min((min(.23,self.xy_speed) if slow else self.xy_speed)/max(math.hypot(*u[:2]),1e-9),
                self.z_speed/max(abs(u[2]),1e-9),math.sqrt(2*self.accel*d))
        requested=max(speed-self.accel*dt,min(cap,speed+self.accel*dt))
        step=min(d,(speed+requested)*.5*dt)
        if step>=d:
            return end,(0.,0.,0.),0.
        return tuple(x+a*step for x,a in zip(goal,u)),tuple(a*requested for a in u),requested
