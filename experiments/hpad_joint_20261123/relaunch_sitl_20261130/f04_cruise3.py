"""Stage-one route and motion contract for the frozen f04 SITL scene."""
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import sys
from xml.etree import ElementTree

from f04_outbound_route import Leg
from hpad_frame import finite_point

HERE = Path(__file__).resolve().parent
CONFIG = HERE / "f04_cruise3.json"
SURVEY = HERE / "evidence/direct_f04_cruise3_design_20261202"
NODES = ("cruise_top", "south_turn", "south_exit", "descent_start", "terminal_gate", "hover")
MAX_XY = (0., .22, .26, .46, .46, .23)
MAX_Z = (.23, 0., 0., 0., .12, .14)
SWEEPS = ((.125, .14), (.16, .17), (.19, .20), (.22, .20), (.22, .20), (.22, .20))
ENTRY_FOOTPRINT = ((13.030, 13.200), (6.900, 7.070), (2.045, 2.53))
TRACKING_CONTROL = {
    "profile": "measured_progress_v1",
    "lookahead_time_s": .16,
    "lookahead_base_m": .012,
    "lookahead_max_m": .050,
    "brake_delay_s": .48,
    "brake_accel_m_s2": .15,
    "terminal_position_gain_s_inv": 1.65,
    "px4_position_gain_xy_s_inv": .95,
    "px4_position_gain_z_s_inv": 1.,
}
# Give PX4 room for unmodeled response; overall commanded velocity is also
# projected into these limits, including PX4's position-error contribution.
TERMINAL_SPEED_MARGIN = {"cruise_top":.96,"descent_start":.97,"terminal_gate":.95,"hover":.84}
STOP_TOLERANCE_XY = .035
STOP_TOLERANCE_Z = .040
STOP_TOLERANCE_V = .065


def dot(a,b):
    return sum(x*y for x,y in zip(a,b))


def clip(value,lo,hi):
    return max(lo,min(value,hi))


@dataclass(frozen=True)
class TrackedSetpoint:
    point: tuple
    feedforward: tuple
    speed: float
    remaining: float
    observed_speed: float
    stopping_distance: float
    planned_limit: float
    lookahead: float


def matched_position_gains(params):
    return all(math.isclose(params.get(param,math.nan), TRACKING_CONTROL[key], abs_tol=1e-6)
               for param,key in (("MPC_XY_P","px4_position_gain_xy_s_inv"),
                                 ("MPC_Z_P","px4_position_gain_z_s_inv")))


def digest(path):
    with Path(path).open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def freeze(path, directory):
    raw = path.read_bytes()
    with (directory / path.name).open("xb") as f:
        f.write(raw)
    return f"{hashlib.sha256(raw).hexdigest()}  {path.name}\n"


@dataclass(frozen=True)
class CruiseLeg(Leg):
    name: str
    xy: float
    z: float
    accel: float
    exit_speed: float = 0.
    brake_m: float = 0.

    def track(self, enu, velocity, previous_speed, dt, *, fly_through=False):
        """Control motion along the surveyed segment with bounded position lookahead.

        Use estimator position/velocity for braking. PX4 already adds a position
        correction to the velocity feedforward: subtract that correction along
        the segment so it cannot add extra along-track speed. The full
        perpendicular position correction still holds the aircraft on the line.
        """
        cfg = TRACKING_CONTROL
        delta = tuple(b-a for a,b in zip(self.start,self.end))
        length = math.hypot(*delta)
        unit = tuple(v/length for v in delta)
        xy = math.hypot(*unit[:2])
        cap = min(self.xy/xy if xy else math.inf,
                  self.z/abs(unit[2]) if unit[2] else math.inf)
        factor=TERMINAL_SPEED_MARGIN.get(self.name,1.)
        cap*=factor
        exit_v = min(cap,self.exit_speed*factor/xy) if xy and fly_through else 0.
        progress = dot(tuple(a-b for a,b in zip(enu,self.start)),unit)
        remain = length-progress
        observed = dot(velocity,unit)
        forward = max(0.,observed-exit_v)
        lag = cfg["brake_delay_s"]
        decel = min(self.accel,cfg["brake_accel_m_s2"])
        if self.brake_m and cap>exit_v:
            braking_distance = self.brake_m/xy if xy else self.brake_m
            decel = min(decel,(cap**2-exit_v**2)/(2*braking_distance))
        stop_distance = forward*lag + (forward**2+2*exit_v*forward)/(2*decel)
        avail = max(0.,remain)
        # Invert distance = excess_speed * delay + (v² - exit_v²) / (2a).
        t = exit_v+decel*lag
        max_forward = exit_v + max(0., math.sqrt(t*t+2*decel*avail)-t)
        allowed = min(cap,max_forward)
        if not fly_through:
            allowed = min(allowed,cfg["terminal_position_gain_s_inv"]*avail)
        if stop_distance>avail and forward>0:
            # Earlier deceleration if the measured speed got ahead of the profile.
            allowed = min(allowed,max(exit_v,allowed-(observed-allowed)*.60))
        speed = min(allowed,max(0.,previous_speed)+self.accel*dt)
        if not fly_through and remain<0.:
            speed = -min(cap*.35,cfg["terminal_position_gain_s_inv"]*abs(remain))
        lookahead = min(cfg["lookahead_max_m"],cfg["lookahead_base_m"]+cfg["lookahead_time_s"]*max(0.,speed))
        q = clip(progress+lookahead,0.,length)
        point = self.end if q==length else tuple(a+u*q for a,u in zip(self.start,unit))
        gains = (cfg["px4_position_gain_xy_s_inv"],)*2 + (cfg["px4_position_gain_z_s_inv"],)
        proportional=tuple(k*(a-b) for k,a,b in zip(gains,point,enu))
        px4_along = dot(unit,proportional)
        ff_along = clip(speed-px4_along,-cap,cap)
        ff=tuple(u*ff_along for u in unit)
        if self.name in TERMINAL_SPEED_MARGIN:
            full=tuple(p+v for p,v in zip(proportional,ff))
            # Fixed-axis correction permits small recentering speed. This still
            # keeps the prescribed moving-axis limit and the surveyed geometry.
            cap_xy=self.xy*factor if self.xy else .065
            mag=math.hypot(*full[:2])
            k=min(1.,cap_xy/mag) if mag else 1.
            cap_z=self.z*factor if self.z else .065
            limited=(*[x*k for x in full[:2]],clip(full[2],-cap_z,cap_z))
            ff=tuple(v-p for v,p in zip(limited,proportional))
        return TrackedSetpoint(point,ff,speed,remain,observed,
                               stop_distance,allowed,lookahead)

    def advance(self, goal, speed, dt, *, end_speed=None):
        end_speed = self.exit_speed if end_speed is None else end_speed
        delta = tuple(b-a for a,b in zip(self.start, self.end))
        horizontal = math.hypot(*delta[:2])
        scale = horizontal or abs(delta[2])
        along = max(0., min(scale, sum((a-b)*v for a,b,v in zip(goal, self.start, delta))
                            * scale / sum(v*v for v in delta)))
        remaining = scale-along
        unit = tuple(v/scale for v in delta)
        cap = self.xy if horizontal else self.z
        if horizontal and delta[2]:
            cap = min(cap, self.z/abs(unit[2]))
        braking = self.accel
        if self.brake_m and cap > end_speed:
            braking = min(braking, (cap**2-end_speed**2)/(2*self.brake_m))
        cap = min(cap, math.sqrt(end_speed**2 + 2*braking*remaining))
        next_speed = min(cap, speed+self.accel*dt)
        step = (speed+next_speed)*.5*dt
        if remaining <= max(step, 1e-8):
            return self.end, tuple(v*end_speed for v in unit), end_speed
        return (tuple(a+(along+step)*v for a,v in zip(self.start,unit)),
                tuple(v*next_speed for v in unit), next_speed)


@dataclass(frozen=True)
class CruiseRoute:
    entry: tuple
    legs: tuple
    plate: tuple
    hover: tuple
    retreat: CruiseLeg
    touchdown: tuple
    landing_margin: float
    landing_speed: float
    dwell: float
    distance: float
    position_tol: float
    speed_tol: float
    survey: dict
    config: dict

    @property
    def touchdown_z(self):
        return self.touchdown[2]

    @classmethod
    def read(cls, *, directory=None, snapshot=False):
        config = (directory if snapshot else HERE)/CONFIG.name
        source = (directory if snapshot else SURVEY)/"route_design.json"
        cfg = json.loads(config.read_text())
        if (cfg["profile"] != "f04_cruise3_stage1" or cfg["coordinate_frame"] != "field_ENU"
                or cfg["units"] != {"position":"m", "speed":"m/s", "acceleration":"m/s^2", "time":"sim_s"}):
            raise ValueError("expected the metre-based f04 stage-one ENU profile")
        if cfg.get("tracking_control") != TRACKING_CONTROL and not (snapshot and "tracking_control" not in cfg):
            raise ValueError("invalid measured-progress tracker and PX4 position gains")
        files = cfg["survey_files_sha256"]
        if set(files) != {"route_design.json", "survey_cruise3.py", "height_profile.npz"}:
            raise ValueError("incomplete f04 survey fingerprint")
        for name, expected in files.items():
            if digest(source.parent/name) != expected:
                raise ValueError(f"f04 survey changed: {name}")
        design = json.loads(source.read_text())
        flags = design["flags"]
        if (design["status"] != "offline_only_no_flight" or flags["dynamic_avoidance_validated"]
                or not flags["terminal_requires_clear_ground_area"]
                or not all(flags[f"{leg}_static_clearance"] for leg in
                           ("hpad_climb","departure","cruise","descent","terminal","retreat"))):
            raise ValueError("incomplete surveyed collision limits")
        if not snapshot:
            for name, expected in design["survey_assets_sha256"].items():
                if digest(name) != expected:
                    raise ValueError(f"f04 scene or vehicle changed: {name}")

        nodes = {k: finite_point(v) for k,v in design["nodes"].items()}
        entry = nodes["hpad_after_handoff"]
        plate = finite_point(design["plate"])
        back = finite_point(design["retreat"])
        ground = finite_point(design["touchdown"])
        reserve_xy,reserve_z = cfg["airframe_reserve"]
        main_accel,terminal_accel = cfg["main_accel"],cfg["terminal_accel"]
        if not ((reserve_xy,reserve_z) == (.085,.075) and 0 < main_accel <= .30
                and 0 < terminal_accel <= .20 and cfg["landing_speed"] == .30
                and cfg["landing_sweep_xy"] == .19 and cfg["retreat_sweep"] == [.17,.16]
                and cfg["ekf2_ev_delay_ms"] == 0 and cfg["hover_position_tolerance"] == .08
                and cfg["hover_speed_tolerance"] == .10
                and design["board_dwell_s"] == 5. and design["board_radius_m"] == .70):
            raise ValueError("unsafe stage-one limits")
        if (tuple(row["node"] for row in cfg["legs"]) != NODES or
                any(nodes[key][2] != 3. for key in NODES[:4]) or
                nodes["terminal_gate"][2] != 2.10 or nodes["hover"][2] != 1.60 or
                back[:2] != ground[:2] or back[2] != 1.60 or not .30 <= ground[2] <= .39 or
                not math.isclose(math.dist(back,nodes["hover"]), .48, abs_tol=1e-7) or
                math.dist(plate,nodes["hover"]) > .70-.08):
            raise ValueError("route endpoints differ from the f04 clearance survey")

        legs = []
        start = entry
        for i,row in enumerate(cfg["legs"]):
            end = nodes[row["node"]]
            xy,z,exit_speed,brake_m = (float(row.get(k,0.)) for k in ("xy","z","exit_speed","brake_m"))
            sweep = tuple(row["sweep"])
            if not (sweep == SWEEPS[i] and 0 <= xy <= MAX_XY[i] and 0 <= z <= MAX_Z[i]
                    and (xy > 0 if start[:2] != end[:2] else xy == 0)
                    and (z > 0 if start[2] != end[2] else z == 0)
                    and 0 <= exit_speed <= xy and 0 <= brake_m <= .60
                    and (exit_speed == 0 or i in (3,4)) and math.dist(start,end) > .05):
                raise ValueError(f"invalid certified leg: {row['node']}")
            legs.append(CruiseLeg(start,end,sweep[0]-reserve_xy,sweep[1]-reserve_z,
                                  row["node"],xy,z,terminal_accel if i==5 else main_accel,
                                  exit_speed,brake_m))
            start=end
        if (not math.isclose(sum(math.dist(leg.start[:2],leg.end[:2]) for leg in legs[:4]),
                             7.8,abs_tol=1e-7)
                or legs[1].end[1]>=legs[1].start[1]
                or legs[2].end[1]!=legs[2].start[1]):
            raise ValueError("certified southern departure and descent mileage required")
        retreat = CruiseLeg(start,back,.17-reserve_xy,.16-reserve_z,"retreat",.20,0.,terminal_accel)
        route = cls(entry,tuple(legs),plate,start,retreat,ground,.19-reserve_xy,cfg["landing_speed"],
                    design["board_dwell_s"],design["board_radius_m"],cfg["hover_position_tolerance"],
                    cfg["hover_speed_tolerance"],design,cfg)
        if directory is not None and not snapshot:
            manifest = freeze(config,directory) + "".join(freeze(source.parent/name,directory) for name in files)
            with (directory/"cruise3_route.sha256").open("x") as f:
                f.write(manifest)
        return route

    def entrance(self, origin):
        return CruiseLeg(origin,self.entry,.065,.10,"entry",.12 if origin[:2]!=self.entry[:2] else 0.,
                         .23 if origin[2]!=self.entry[2] else 0.,.20)

    def site_clear(self, run_dir):
        """Use verified model inventory and fixed scene geometry for terminal clearance."""
        proof = run_dir/"scene_inventory.txt"
        if not proof.is_file():
            return False
        world = next(Path(p) for p in self.survey["survey_assets_sha256"] if p.endswith("rm27_hangar_front_tag.sdf"))
        root = ElementTree.parse(world).getroot().find("world")
        if root is None or root.get("name") != self.cfg_world:
            return False
        names = self.config["static_model_names"]
        world_static = {item.get("name") for item in root.findall("model") if item.findtext("static")=="true"}
        included = {item.findtext("name"):item.findtext("uri") for item in root.findall("include")}
        arena = HERE/"evidence/arena_texture_tuned_f04/rmuc_2027/model.sdf"
        if (world_static != set(names)-{"rmuc_2027"} or len(root.findall("model")) != len(world_static)
                or root.findall(".//actor") or included != {"rmuc_2027":"model://rmuc_2027",
                                                           self.config["vehicle_model"]:"model://drone_harrier"}
                or ElementTree.parse(arena).findtext("model/static") != "true"):
            return False
        expected = set(names) | {self.config["vehicle_model"]}
        models = {line.strip()[2:] for line in proof.read_text().splitlines() if line.strip().startswith("- ")}
        return models == expected

    @property
    def cfg_world(self):
        return self.config["gazebo_world"]


if __name__ == "__main__":
    route = CruiseRoute.read(directory=Path(sys.argv[1]) if len(sys.argv)>1 else None)
    print(f"{route.config['profile']}: {len(route.legs)} surveyed legs and a verified retreat column")
