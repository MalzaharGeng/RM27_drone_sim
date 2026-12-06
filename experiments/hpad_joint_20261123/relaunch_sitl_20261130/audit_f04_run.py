"""Independent acceptance: align ULog with Gazebo exposure time, never publish."""
import argparse
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np
from pyulog import ULog

from f04_outbound_route import Route

HERE=Path(__file__).resolve().parent


def read_jsonl(path):
    return [json.loads(x) for x in path.read_text().splitlines()] if path.is_file() else []


def audit(d):
    cfg=json.loads((HERE/"f04_acceptance.json").read_text())
    r=json.loads((d/"control_result.json").read_text()) if (d/"control_result.json").exists() else {}
    rows=read_jsonl(d/"timeline.jsonl")
    fb=read_jsonl(d/"feedback.jsonl")
    targets=read_jsonl(d/"setpoints.jsonl")
    files=list(d.rglob("*.ulg"))
    metrics={}
    checks={"single_ulog":len(files)==1}
    if not files:
        return {"verdict":"FAIL","checks":checks,"metrics":metrics,"controller":r}
    log=ULog(str(files[0]))
    def data(name):
        return next((x.data for x in log.data_list if x.name==name and x.multi_id==0),{})
    def array(name,field):
        return data(name).get(field,np.array([]))
    def sec(name,idx):
        return float(array(name,"timestamp")[idx])/1e6
    def first(pred):
        ids=np.flatnonzero(pred)
        return int(ids[0]) if len(ids) else None
    def event(name,stage=None):
        return next((x for x in rows if x["event"]==name and (stage is None or
                    x.get("stage",x.get("phase"))==stage)),None)
    def all_zero(data_mask):
        a=data("actuator_outputs")
        return bool(np.count_nonzero(data_mask)) and all(np.isfinite(a[f"output[{i}]"][data_mask]).all()
                  and np.max(np.abs(a[f"output[{i}]"][data_mask]))<=.001 for i in range(4))
    opened=(d/"f04_opened.txt").read_text().splitlines() if (d/"f04_opened.txt").exists() else []
    ext=array("vehicle_command","from_external")==1
    sources=array("vehicle_command","source_system")[ext]
    cmds=array("vehicle_command","command")[ext]
    p1=array("vehicle_command","param1")[ext]
    p2=array("vehicle_command","param2")[ext]
    cmdts=array("vehicle_command","timestamp")[ext]/1e6
    ack=[(x["action"],x["result"]) for x in rows if x["event"]=="ack"]
    at=array("actuator_outputs","timestamp")/1e6
    ss=array("vehicle_status","arming_state")
    off=array("vehicle_status","nav_state")==14
    disarmed=not bool(np.any(ss==2))
    rc=array("manual_control_setpoint","valid")
    arming=(cmds==400)&(p1==1)&(p2==0)
    disarming=(cmds==400)&(p1==0)&(p2==0)
    checks.update(f04_loaded=len(set(opened))==32 and "model.sdf" in opened,
                  exactly_one_start=r.get("start_count")==1,
                  one_external_writer=bool(len(sources) and np.all(sources==245)),
                  no_rc=not data("input_rc") and not np.any(rc) and log.initial_parameters.get("COM_RC_IN_MODE")==4,
                  preflight_pass=bool(np.any((array("vehicle_status","pre_flight_checks_pass")==1)&off)),
                  configured_px4_protection=log.initial_parameters.get("COM_OBL_RC_ACT")==4)
    metrics.update(ulog=str(files[0].relative_to(d)),motor_samples=len(at),
                   motor_peak=[float(np.max(array("actuator_outputs",f"output[{i}]"),initial=0)) for i in range(4)],
                   external_commands=[dict(command=int(k),param1=float(a),param2=float(b),sim_s=float(t))
                                      for k,a,b,t in zip(cmds,p1,p2,cmdts)],ack=ack,
                   px4_preflight_pass_frames=int(np.count_nonzero(array("vehicle_status","pre_flight_checks_pass"))))
    params={**log.initial_parameters,"changes":log.changed_parameters}
    parameters=d/"px4_parameters.json"
    if not parameters.exists():
        with parameters.open("x") as f:
            f.write(json.dumps(params,indent=2)+"\n")
    if r.get("scope","").startswith("disarmed"):
        checks.update(controller=r.get("verdict")=="PASS",disarmed=disarmed,all_motors_zero=all_zero(at>=0),
                      mode_acquired_then_released=ack==[("OFFBOARD",0),("RELEASE",0)] and list(cmds)==[176,176])
        # New ToF runs must prove range delivery while the rest of the
        # sensor stack is operating, not just an isolated lidar startup.
        engine=d/"tof_sim_engine.txt"
        aid=d/"tof_height_aid.txt"
        if engine.is_file() and aid.is_file() and aid.read_text().strip()=="1":
            ranges=d/"tof_observations.csv"
            with ranges.open(newline="") as f:
                readings=list(csv.DictReader(f))
            begin=event("stage","PREFLIGHT")
            end=event("finish")
            stamps=sorted({int(row["sim_us"]) for row in readings if row["valid"]=="1"
                and begin and end and begin["sim_s"]<=int(row["sim_us"])/1e6<=end["sim_s"]
                and .020<float(row["range_m"])<.065})
            checks["tof_preflight"]=bool(engine.read_text().strip()=="ogre" and len(stamps)>=20
                and stamps[-1]-stamps[0]>=650_000
                and max(b-a for a,b in zip(stamps,stamps[1:]))<=120_000)
            metrics["tof_preflight_fresh_frames"]=len(stamps)
        return {"verdict":"PASS" if all(checks.values()) else "FAIL","checks":checks,"metrics":metrics,"controller":r}
    ck=r.get("scope")
    plan=d/"outbound_route.json"
    route=Route.read(plan) if plan.exists() else None
    low=r.get("excitation")=="right_low"
    pos=event("stage","HPAD_HOLD")
    handoff=event("stage","POSITION_REQUEST")
    viba=event("viba2")
    excite=event("stage","EXCITE")
    hover=event("hover_confirmed","HPAD_CENTER" if ck=="short" else "BOARD_HOVER")
    land=event("planned_landing_contact")
    reference=event("flight_reference")
    rel=array("vehicle_land_detected","landed")==0
    snd=array("vehicle_land_detected","ground_contact")==0
    take=first(rel&snd)
    motfirst=first(ss==2)
    latest=first((ss==1)&(array("vehicle_status","timestamp")>
                              (array("vehicle_status","timestamp")[motfirst] if motfirst is not None else sys.maxsize)))
    take_s=sec("vehicle_land_detected",take) if take is not None and take>0 else None
    arm_s=sec("vehicle_status",motfirst) if motfirst is not None else None
    stop_s=sec("vehicle_status",latest) if latest is not None else None
    checks.update(controller=r.get("verdict")=="CONTROLLER_PASS",normal_arm=bool(sum(arming)==1 and arm_s
                  and ("ARM",0) in ack),offboard_position_active=bool(pos and handoff and
                  np.any((array("vehicle_control_mode","flag_control_offboard_enabled")==1)&
                         (array("vehicle_control_mode","flag_control_position_enabled")==1))),
                  no_px4_failsafe=not bool(np.any(array("vehicle_status","failsafe"))),
                  measured_liftoff=bool(take_s and arm_s and take_s>arm_s and max(metrics["motor_peak"])>500),
                  viba2=bool(viba and "start VIBA 2" in (d/"vio.log").read_text(errors="replace")),
                  hover_dwell=bool(hover and hover["dwell_s"]>=(route.dwell if route else cfg["position_stable_s"])),
                  planned_contact=bool(land and hover and land["sim_s"]>hover["sim_s"]),
                  normal_disarm_and_stop=bool(sum(disarming)==1 and stop_s and ("DISARM",0) in ack
                                              and all_zero(at>stop_s+.15)))
    metrics.update(arm_sim_s=arm_s,liftoff_px4_sim_s=take_s,disarm_sim_s=stop_s,
                   viba2=viba,hover=hover,handoff=handoff,landing=land)
    if handoff:
        loc=[x for x in fb if x["event"]=="local_position" and x["mono_s"]<=handoff["mono_s"]]
        setp=next((x for x in targets if x["event"]=="position"),None)
        checks["first_position_current"]=bool(loc and setp and math.dist(loc[-1]["ned"],setp["ned"])<=.03
                                               and abs(math.remainder(loc[-1]["heading"]-setp["yaw"],math.tau))<=.03)
    if pos and handoff and hover:
        a,b=handoff["sim_s"]-.9,hover["sim_s"]
        f=data("estimator_status_flags")
        if f:
            chosen=(f["timestamp"]/1e6>=a)&(f["timestamp"]/1e6<=b)
            checks["continuous_fusion"]=bool(chosen.any() and all(np.all(f[k][chosen]) for k in
                                               ("cs_ev_pos","cs_ev_vel","cs_ev_hgt")))
    tfile=d/"truth.csv"
    truth=list(csv.DictReader(tfile.open())) if tfile.exists() else []
    def frames(a,b):
        return [x for x in truth if a<=float(x["sim_us"])/1e6<=b]
    def point(x):
        return [float(x[k]) for k in ("x","y","z")]
    if route:
        out=event("stage","OUTBOUND")
        to_board=event("stage","BOARD_HOVER")
        if out:
            end=to_board["sim_s"] if to_board else max((float(x["sim_us"])/1e6 for x in truth),default=out["sim_s"])
            path_frames=frames(out["sim_s"],end)
            metrics.update(route_start_sim_s=out["sim_s"],route_time_s=end-out["sim_s"],
                           route_time_complete=bool(to_board),route_peak_truth_enu_m=max(
                               (point(x)[2] for x in path_frames),default=None))
            reaches=[x for x in rows if x["event"]=="waypoint_reached"]
            checks["certified_route_waypoints"]=[x["index"] for x in reaches]==list(range(len(route.legs)))
            if checks["certified_route_waypoints"]:
                previous=out["sim_s"]
                envelope=[]
                for leg,x in zip(route.legs,reaches):
                    err=[leg.error(point(t)) for t in frames(previous,x["sim_s"])]
                    envelope.append([max((q[i] for q in err),default=math.inf) for i in range(2)])
                    previous=x["sim_s"]
                metrics["truth_route_track_error_xy_z_m"]=envelope
                checks["truth_in_certified_route"]=all(x<=leg.limit and z<=leg.vertical_limit
                                                      for (x,z),leg in zip(envelope,route.legs))
        for key in ("certified_route_waypoints","truth_in_certified_route"):
            checks.setdefault(key,False)
    if truth and arm_s:
        t0=frames(arm_s-1.,arm_s)
        if t0:
            z0=point(t0[-1])[2]
            raised=frames(arm_s,stop_s or math.inf)
            h=[point(x)[2]-z0 for x in raised]
            metrics["truth_peak_relative_height_m"]=max(h,default=0.)
            checks["truth_liftoff"]=max(h,default=0.)>=(.18 if low else .48)
            if excite and viba:
                motion=frames(excite["sim_s"]+.4,viba["sim_s"])
                if motion:
                    xs=[point(x) for x in motion]
                    dv=np.ptp(np.array(xs),axis=0)
                    metrics["excitation_truth_peak_to_peak_m"]=dv.tolist()
                    checks["physical_excitation"]=dv[2]>=(.07 if low else .16) and math.hypot(*dv[:2])>=.035
                    if low:
                        hm=np.array(xs)[:,2]-z0
                        metrics["truth_excitation_median_relative_height_m"]=float(np.median(hm))
                        metrics["truth_excitation_height_range_m"]=[float(np.min(hm)),float(np.max(hm))]
                        metrics["front_tag_audit_median_max_m"]=cfg["front_tag_audit_median_max_m"]
                        checks["front_tag_altitude"]=bool(.23<=np.median(hm)<=cfg["front_tag_audit_median_max_m"] and
                                                     np.quantile(hm,.95)<=.52 and np.quantile(hm,.05)>=.12)
    if hover and land:
        expected=[*reference["tag_xy_enu"],cfg["hpad_model_ground_z_m"]] if ck=="short" else (route.hover if route else cfg["board_hover_enu_m"])
        ho=frames(hover["sim_s"]-hover["dwell_s"],hover["sim_s"])
        if ho:
            errors=[math.dist(point(x)[:2],expected[:2]) for x in ho]
            speed=[math.hypot(*(float(x[k]) for k in ("vx","vy","vz"))) for x in ho]
            metrics["truth_hover_max_xy_m"]=max(errors)
            metrics["truth_hover_max_speed_m_s"]=max(speed)
            checks["truth_hover"]=len(ho)>=15 and max(errors)<=(.26 if ck=="short" else .55) and max(speed)<=.26
            if route:
                distances=[math.dist(point(x),route.plate) for x in ho]
                stamps=[float(x["sim_us"])/1e6 for x in ho]
                start=hover["sim_s"]-hover["dwell_s"]
                metrics["truth_board_distance_range_m"]=[min(distances),max(distances)]
                metrics["truth_board_hover_observed_s"]=stamps[-1]-stamps[0]
                metrics["hover_truth_boundary_gap_s"]=[stamps[0]-start,hover["sim_s"]-stamps[-1]]
                checks["truth_hover"]=(max(distances)<=route.distance and max(speed)<=.20
                    and stamps[0]-start<=.05 and hover["sim_s"]-stamps[-1]<=.05
                    and max(np.diff(stamps),default=math.inf)<=.075 and stamps[-1]-stamps[0]>=route.dwell-.05)
        end=frames(stop_s or land["sim_s"],(stop_s or land["sim_s"])+1.)
        if end:
            landing=point(end[-1])
            bounds=([cfg["hpad_model_ground_z_m"]-.07,cfg["hpad_model_ground_z_m"]+.07] if ck=="short"
                    else cfg["audit_board_landing_z_range_m"])
            metrics["truth_touchdown_enu_m"]=landing
            checks["truth_landing"]=(bounds[0]<=landing[2]<=bounds[1]
                and math.dist(landing[:2],route.retreat.end[:2] if route else expected[:2])
                <=(.108 if route else cfg["audit_hpad_xy_tolerance_m" if ck=="short" else "audit_board_xy_tolerance_m"]))
    if low:
        checks.setdefault("front_tag_altitude",False)
    for name in ("continuous_fusion","first_position_current","truth_hover","truth_landing","truth_liftoff","physical_excitation"):
        checks.setdefault(name,False)
    return {"verdict":"PASS" if all(checks.values()) else "FAIL","checks":checks,"metrics":metrics,"controller":r}


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("directory",type=Path)
    p.add_argument("--review-id",help="record a revised audit separately and preserve the original")
    a=p.parse_args()
    if a.review_id and not a.review_id.replace("_","").isalnum():
        p.error("review id must be alphanumeric (underscore permitted)")
    output=a.directory/(f"flight_audit_{a.review_id}.json" if a.review_id else "flight_audit.json")
    if output.exists():
        p.error("will not overwrite a previous audit")
    r=audit(a.directory)
    if a.review_id:
        r["review_id"]=a.review_id
        r["original_audit"]="flight_audit.json"
    with output.open("x") as f:
        f.write(json.dumps(r,indent=2)+"\n")
    print(r["verdict"], {k:v for k,v in r["checks"].items() if not v})
    raise SystemExit(int(r["verdict"]!="PASS"))
