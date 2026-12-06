"""Independent first-stage verification; Gazebo truth is used only here."""
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np
from pyulog import ULog

from audit_f04_run import audit, read_jsonl
from f04_cruise3 import CruiseRoute
from stage1_replay import analyse, dataset


def at_or_before(data,t):
    i=np.searchsorted(data["timestamp"],round(t*1e6),side="right")-1
    return int(i) if i>=0 else None


def continuous(data,a,b,keys,max_gap):
    if not data or b<a:
        return False
    i=at_or_before(data,a)
    if i is None:
        return False
    ts=data["timestamp"]/1e6
    j=np.searchsorted(ts,b,side="right")
    return bool(i<j and np.max(np.diff(np.r_[ts[i:j],b]),initial=0)<=max_gap
                and all(np.all(data[k][i:j]) for k in keys))


def truth_hover(ts,points,vel,a,b,route):
    """Bracket the controller window with real samples; never fill holes."""
    i=np.searchsorted(ts,a,side="right")-1
    j=np.searchsorted(ts,b,side="left")
    if i<0 or j>=len(ts) or j<=i:
        return False,{}
    sl=slice(i,j+1)
    time=ts[sl]
    gaps=np.diff(time)
    distance=np.linalg.norm(points[sl]-route.plate,axis=1)
    errors=np.linalg.norm(points[sl]-route.hover,axis=1)
    speed=np.linalg.norm(vel[sl],axis=1)
    result=dict(start_sim_s=float(time[0]),end_sim_s=float(time[-1]),
                sample_count=len(time),covered_s=float(time[-1]-time[0]),
                largest_sample_gap_s=float(np.max(gaps)),boundary_gaps_s=[float(a-time[0]),float(time[-1]-b)],
                distance_range_m=[float(min(distance)),float(max(distance))],
                max_position_error_m=float(max(errors)),max_speed_m_s=float(max(speed)))
    good=(b-a>=route.dwell and result["covered_s"]>=route.dwell
          and 0<min(gaps)<=max(gaps)<=.075 and max(result["boundary_gaps_s"])<=.05
          and np.isfinite(speed).all() and max(distance)<=route.distance
          and max(errors)<=route.position_tol and max(speed)<=route.speed_tol)
    return bool(good),result


def audit_stage1(directory):
    route=CruiseRoute.read(directory=directory,snapshot=True)
    base=audit(directory)
    c,m=base["checks"],base["metrics"]
    log=ULog(str(directory/m["ulog"]))
    raw=analyse(directory)
    timeline=read_jsonl(directory/"timeline.jsonl")
    feedback=read_jsonl(directory/"feedback.jsonl")
    sps=read_jsonl(directory/"setpoints.jsonl")
    def event(name,phase=None,**eq):
        return next((r for r in timeline if r["event"]==name and (phase is None or r["phase"]==phase)
                     and all(r.get(k)==v for k,v in eq.items())),None)
    def sec(row):
        return row["sim_s"] if row else None
    start=event("start")
    excite=event("stage","EXCITE")
    pos=event("stage","HPAD_HOLD")
    handoff=event("stage","POSITION_REQUEST")
    depart=event("stage","ROUTE_ENTRY")
    out=event("stage","OUTBOUND")
    gate=event("terminal_gate")
    hover=event("hover_confirmed","BOARD_HOVER")
    hover_entry=event("stage","BOARD_HOVER")
    ret=event("stage","BOARD_RETREAT")
    land=event("stage","LAND")
    contact=event("planned_landing_contact")
    viba=event("viba2")
    orb_file=directory/"orb_init_metrics.csv"
    orb=list(csv.DictReader(orb_file.open())) if orb_file.is_file() else []
    ba2=next((r for r in orb if r["stage"]=="2" and r["completed"]=="1"
              and float(r["mTinit_before"])>=10.),None)
    c["viba2"]=bool(c["viba2"] and ba2 and float(ba2["trigger_sensor_time"])<=sec(viba))
    if ba2:
        m["orb_viba2_trigger_sim_s"]=float(ba2["trigger_sensor_time"])
        m["orb_viba2_motion_s"]=float(ba2["mTinit_before"])
    f=dataset(log,"estimator_status_flags")
    status=dataset(log,"vehicle_status")
    mode=dataset(log,"vehicle_control_mode")
    local=dataset(log,"vehicle_local_position")
    motors=dataset(log,"actuator_outputs")
    truth_file=directory/"truth.csv"
    truth=list(csv.DictReader(truth_file.open())) if truth_file.exists() else []
    t=np.array([float(r["sim_us"])/1e6 for r in truth])
    points=np.array([[float(r[k]) for k in ("x","y","z")] for r in truth]).reshape(-1,3)
    vel=np.array([[float(r[k]) for k in ("vx","vy","vz")] for r in truth]).reshape(-1,3)
    arm=m["arm_sim_s"]
    stop=m["disarm_sim_s"]
    flags=("cs_ev_pos","cs_ev_vel","cs_ev_hgt")
    mode_keys=("flag_control_offboard_enabled","flag_control_position_enabled",
               "flag_multicopter_position_control_enabled","flag_armed")

    start_sim=sec(start)
    if start and start_sim is None and len(t)>1:
        wall=np.array([int(r["recv_mono_us"]) for r in truth])
        query=start["mono_s"]*1e6
        i=np.searchsorted(wall,query)
        if 0<i<len(wall) and 0<wall[i]-wall[i-1]<=75_000:
            start_sim=float(np.interp(query,wall[i-1:i+1],t[i-1:i+1]))
            m["start_sim_time_source"]="interpolated from independent Gazebo truth recorder monotonic receive times"
            m["start_sim_time_bracket_s"]=t[i-1:i+1].tolist()
    m.update(start_sim_s=start_sim,excitation_start_sim_s=sec(excite),position_active_sim_s=sec(pos),
             position_settled_sim_s=sec(depart),gate=gate,
             controller_exit_status=(directory/"controller_exit_status.txt").read_text().strip()
                                        if (directory/"controller_exit_status.txt").exists() else None,
             launcher_exit_status=(directory/"launcher_exit_status.txt").read_text().strip()
                                        if (directory/"launcher_exit_status.txt").exists() else None,
             fusion_changes=raw["fusion_changes"],reference_resets=raw["local_reference_changes"],
             bridge_fault=raw["bridge_airborne_fault"],first_controller_withdrawal=raw["controller_withdrawal"])
    c["exactly_one_start"] &= (sum(r["event"]=="start" for r in timeline)==1 and
                               (directory/"start.accepted").read_text().strip()==directory.name
                               if (directory/"start.accepted").exists() else False)
    c["viewer_observed"]=(directory/"viewer_window.txt").is_file() and bool((directory/"viewer_window.txt").read_text().strip())
    c["configured_ev_timing"]=(log.initial_parameters.get("EKF2_EV_DELAY")==0
                                 and log.initial_parameters.get("EKF2_DELAY_MAX")==200)
    if arm and len(t):
        ground=np.flatnonzero((t>=arm-.4)&(t<arm))
        if len(ground):
            z0=float(np.median(points[ground,2]))
            lift=np.flatnonzero((t>=arm)&(points[:,2]>z0+.05))
            if len(lift):
                m["truth_liftoff_sim_s"]=float(t[lift[0]])
            init_end=sec(viba) or sec(depart) or sec(raw["controller_withdrawal"]) or t[-1]
            chosen=(t>=arm)&(t<=init_end)
            if np.any(chosen):
                m["bootstrap_truth_peak_enu_m"]=float(np.max(points[chosen,2]))
            if excite:
                baseline=points[ground[-1],:2]
                k=min(np.searchsorted(t,sec(excite)),len(t)-1)
                m["truth_shift_before_excitation_east_north_m"]=(points[k,:2]-baseline).tolist()
            if excite and viba:
                m["initialization_s"]={k:sec(viba)-start_t for k,start_t in
                    (("from_start",start_sim),("from_truth_liftoff",m.get("truth_liftoff_sim_s")),
                     ("from_excitation",sec(excite))) if start_t is not None}
    start_motion=sec(out)
    if start_motion is not None:
        until=sec(hover) or sec(raw["controller_withdrawal"]) or t[-1]
        pilot=(t>=start_motion)&(t<=until)
        if np.any(pilot):
            m["route_truth_peak_enu_m"]=float(np.max(points[pilot,2]))
            m["route_truth_peak_horizontal_speed_m_s"]=float(np.nanmax(np.linalg.norm(vel[pilot,:2],axis=1)))
            m["route_truth_peak_vertical_speed_m_s"]=float(np.nanmax(np.abs(vel[pilot,2])))
            m["route_truth_total_horizontal_m"]=float(np.linalg.norm(np.diff(points[pilot,:2],axis=0),axis=1).sum())
        reaches=[r for r in timeline if r["event"]=="waypoint_reached"]
        c["certified_route_waypoints"]=[r["leg"] for r in reaches]==[leg.name for leg in route.legs]
        envelope=[]
        previous=out
        for leg,end in zip(route.legs,reaches):
            mask=(t>=sec(previous))&(t<=sec(end))
            errors=np.array([leg.error(p) for p in points[mask]])
            envelope.append(dict(leg=leg.name,samples=int(sum(mask)),within_verified_sweep=bool(len(errors)
                                 and np.all(errors[:,0]<=leg.limit) and np.all(errors[:,1]<=leg.vertical_limit)),
                                 max_horizontal_m=float(np.max(errors[:,0])) if len(errors) else None,
                                 max_vertical_m=float(np.max(errors[:,1])) if len(errors) else None))
            previous=end
        m["truth_route_envelope"]=envelope
        c["truth_in_certified_route"]=c["certified_route_waypoints"] and all(x["within_verified_sweep"] for x in envelope)
        top=event("waypoint_reached",leg="cruise_top")
        drop=event("waypoint_reached",leg="descent_start")
        if top and drop:
            i=np.searchsorted(t,sec(top))
            j=np.searchsorted(t,sec(drop))
            m["first_descent_reference_enu"]=list(route.legs[3].end)
            m["truth_horizontal_m_at_descent_command"]=float(np.linalg.norm(np.diff(points[i:j+1,:2],axis=0),axis=1).sum())
            for k in range(j,len(t)):
                k1=np.searchsorted(t,t[k]+.12)
                if k1<len(t) and np.all(vel[k:k1+1,2]<-.025):
                    m["first_sustained_truth_descent_sim_s"]=float(t[k])
                    m["truth_horizontal_m_at_measured_descent"]=float(np.linalg.norm(
                        np.diff(points[i:k+1,:2],axis=0),axis=1).sum())
                    break
    c.setdefault("certified_route_waypoints",False)
    c.setdefault("truth_in_certified_route",False)
    c["terminal_clearance"]=bool(gate and gate["clear"] and route.site_clear(directory))
    if pos and handoff:
        i=at_or_before(mode,sec(pos))
        c["offboard_position_active"]=bool(i is not None and all(mode[k][i] for k in mode_keys))
    if handoff and pos:
        the_end=sec(hover) or sec(raw["controller_withdrawal"]) or sec(depart) or sec(pos)
        reg=event("hpad_position_frame_registered")
        resets=raw["local_reference_changes"]
        c["continuous_fusion"]=bool(reg and continuous(f,sec(handoff)-.9,the_end,flags,1.08)
                 and not any(sec(reg)<r["time_s"]<=the_end for r in resets))
    if hover:
        a,b=sec(hover)-hover["dwell_s"],sec(hover)
        c["truth_hover"],m["truth_hover_window"]=truth_hover(t,points,vel,a,b,route)
        eligible=[r for r in feedback if r["event"]=="hover_window" and a-1e-6<=r["sim_s"]<=b+1e-6]
        ticks=np.array([sec(r) for r in eligible])
        c["hover_dwell"]=bool(len(ticks)>1 and abs(ticks[0]-a)<1e-5 and abs(ticks[-1]-b)<1e-5
               and np.max(np.diff(ticks))<=.10 and all(r["eligible"] for r in eligible)
               and b-a>=route.dwell and continuous(f,a,b,flags,1.08)
               and continuous(mode,a,b,mode_keys,.62))
        if depart:
            m["position_hold_to_hover_done_s"]=b-sec(depart)
    if ret and land:
        r=(t>=sec(ret))&(t<=sec(land))
        c["truth_retreat"]=bool(np.any(r) and all(route.retreat.contains(p) for p in points[r])
                          and math.dist(points[np.flatnonzero(r)[-1],:2],route.retreat.end[:2])<=.085)
    else:
        c["truth_retreat"]=False
    c["truth_landing"]=False
    if stop is not None and len(t):
        last=np.flatnonzero(t>=stop)
        m["final_truth_enu"]=points[-1].tolist()
        m["final_truth_speed_m_s"]=float(np.linalg.norm(vel[-1]))
        if contact and len(last):
            chosen=(t>=sec(contact)-.05)&(t<=stop+.25)
            m["truth_touchdown_enu_m"]=points[last[-1]].tolist()
            c["truth_landing"]=(np.any(chosen) and
                np.all(np.linalg.norm(points[chosen,:2]-route.touchdown[:2],axis=1)<=route.landing_margin)
                and np.all(np.abs(points[chosen,2]-route.touchdown_z)<=.07)
                and np.max(np.linalg.norm(vel[chosen],axis=1))<=.08)
    if motors:
        m["final_motor_outputs"]=[float(motors[f"output[{i}]"][-1]) for i in range(4)]
        if stop is not None:
            frames=motors["timestamp"]/1e6
            zero=(frames>=stop)&np.logical_and.reduce([np.abs(motors[f"output[{i}]"])<=.001 for i in range(4)])
            m["post_disarm_zero_frames"]=int(np.sum(zero))
        else:
            m["post_disarm_zero_frames"]=0
    fault=np.flatnonzero(status["failsafe"]==1) if status else []
    protect_land=dataset(log,"vehicle_land_detected")
    if len(fault) and protect_land:
        idx=np.flatnonzero((protect_land["timestamp"]>=status["timestamp"][fault[0]])
                            & protect_land["landed"] & protect_land["ground_contact"])
        if len(idx):
            m["protection_landed_sim_s"]=int(protect_land["timestamp"][idx[0]])/1e6
    if len(fault):
        m["protection_first_sim_s"]=int(status["timestamp"][fault[0]])/1e6
        m["protection_mode"]=int(status["nav_state"][fault[0]])
    c["normal_disarm_and_stop"] &= bool(contact and land and ret and stop and
                                      sec(ret)<sec(land)<sec(contact)<stop)
    c["truth_landing"] = bool(c["truth_landing"])
    stage_names=[
        ("start",c["exactly_one_start"],True),
        ("takeoff",c["normal_arm"] and c["truth_liftoff"] and c["preflight_pass"],bool(start)),
        ("viba2",c["viba2"] and c["physical_excitation"] and c["front_tag_altitude"],bool(excite)),
        ("position_handoff",c["offboard_position_active"] and c["first_position_current"] and c["continuous_fusion"],bool(viba)),
        ("cruise_descent",c["certified_route_waypoints"] and c["truth_in_certified_route"] and c["terminal_clearance"],bool(depart)),
        ("board_hover",c["hover_dwell"] and c["truth_hover"],bool(hover_entry)),
        ("retreat_land_stop",c["truth_retreat"] and c["planned_contact"] and c["truth_landing"]
                            and c["normal_disarm_and_stop"],bool(ret)),
    ]
    base["stages"]={name:("PASS" if passed else "FAIL" if reached else "NOT_REACHED")
                    for name,passed,reached in stage_names}
    base["verdict"]="PASS" if all(c.values()) else "FAIL"
    return base


if __name__=="__main__":
    directory=Path(sys.argv[1])
    r=audit_stage1(directory)
    with (directory/"flight_audit.json").open("x") as f:
        f.write(json.dumps(r,indent=2,allow_nan=False)+"\n")
    print(r["verdict"],[k for k,v in r["checks"].items() if not v])
    raise SystemExit(r["verdict"]!="PASS")
