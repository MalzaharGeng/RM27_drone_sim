import argparse,csv,json,math
from pathlib import Path
import numpy as np
from pyulog import ULog

def interp(stamp,t,coords):
    return np.stack([np.interp(stamp,t,axis) for axis in np.asarray(coords).T],axis=-1)

def investigate(d):
    def read(f):
        return [json.loads(l) for l in (d/f).open()]
    e=read("timeline.jsonl")
    find=lambda key: next(x for x in e if x["event"]==key)
    phase=lambda key: next(x for x in e if x["event"]=="stage" and x["phase"]==key)
    reg=find("hpad_position_frame_registered")
    rt=phase("RETURN_ROUTE")
    turn=phase("TURN_HPAD")["sim_s"]
    acq=phase("RETURN_ACQUIRE")
    wait=next((x for x in e if x["event"]=="front_tag_wait_in_corridor"),None)
    exit_=next((x for x in e if x["event"]=="stage" and x.get("first_failure")),None)
    truth=list(csv.DictReader((d/"truth.csv").open()))
    t=np.array([int(r["sim_us"])/1e6 for r in truth])
    xyz=np.array([[float(r[k]) for k in "xyz"] for r in truth])
    u=ULog(str(next(d.glob("px4/**/*.ulg"))))
    data={x.name:x.data for x in u.data_list if x.multi_id==0}
    p=data["vehicle_local_position"]
    ev=data["vehicle_visual_odometry"]
    ins=data["estimator_aid_src_ev_pos"]
    f=data["estimator_status_flags"]
    c,s=math.cos(reg["yaw_delta"]),math.sin(reg["yaw_delta"])
    m=np.array([[-s,c,0.],[c,s,0.],[0.,0.,-1.]])
    rot=lambda pp: np.asarray(pp)@m.T
    enu=lambda pp: np.asarray(reg["enu_pad"])+rot(pp-reg["px4_pad_ned"])
    lp=enu(np.column_stack([p[k] for k in "xyz"]))
    vp=enu(np.column_stack([ev[f"position[{i}]"] for i in range(3)]))
    lt=p["timestamp_sample"]/1e6
    vt=ev["timestamp_sample"]/1e6
    l=lambda sec: interp(sec,lt,lp)
    v=lambda sec: interp(sec,vt,vp)
    g=lambda sec: interp(sec,t,xyz)
    turn_read=read("turn_down_hold.jsonl")
    flow_begin=turn_read[0]["exposure_us"]/1e6
    flow_end=turn_read[-1]["exposure_us"]/1e6
    turn_corr=rot(rt["correction_ned"])
    shift=np.asarray(acq["enu"])-enu(np.array(acq["ground_ned"]))
    def corrected(sec):
        p0=l(sec)
        return p0+np.clip((p0[...,0]-20.61)/(24.18-20.61),0.,1.)[...,None]*shift-turn_corr
    out=dict(final_board_correction_enu_m=shift.tolist(),turn_correction_enu_m=turn_corr.tolist(),poses=[],front={})
    marks=[("start_registration",reg["sim_s"]),("outbound_cruise",67.),("board_stop",phase("BOARD_RELEASE")["sim_s"]),("relaunch",phase("RELAUNCH")["sim_s"]),("turn_start",turn),("flow_anchor",flow_begin),
           *[(f"turn_{round(f*100)}pct",turn+(rt["sim_s"]-turn)*f) for f in [.25,.50,.75]],
           ("return_begin",rt["sim_s"])]
    marks.extend((f'leg_{x["leg"]}',x["sim_s"]) for x in e if x["event"]=="return_waypoint")
    marks.extend((f'front_{name}',value["sim_s"]) for name,value in (("takeover",next((x for x in e if x["event"]=="front_tag_takeover"),None)),("hold",wait),("last_active",exit_)) if value is not None)
    for name,sec in marks:
        truth=g(sec); local=l(sec); vision=v(sec)
        r=dict(phase=name,sim_s=sec,truth_enu_m=truth.tolist(),ekf_minus_truth_m=(local-truth).tolist(),ev_minus_truth_m=(vision-truth).tolist())
        if sec>=rt["sim_s"]:
            r["return_base_minus_truth_m"]=(corrected(sec)-truth).tolist()
        out["poses"].append(r)
    out["turn_relative_check"]=dict(exposure_start_s=flow_begin,exposure_end_s=flow_end,
        measured_flow_enu_m=[*turn_read[-1]["offset_enu_m"],turn_read[-1]["height_change_m"]],
        true_displacement_m=(g(flow_end)-g(flow_begin)).tolist(),
        ekf_displacement_m=(l(flow_end)-l(flow_begin)).tolist(),
        ev_displacement_m=(v(flow_end)-v(flow_begin)).tolist())
    front=[x for x in read("return_front_tag.jsonl") if rt["sim_s"]<=x["exposure_us"]/1e6<exit_["sim_s"]]
    med=lambda a: np.median(a,axis=0)
    front_t=np.array([r["exposure_us"]/1e6 for r in front])
    tags=np.array([r["xyz"] for r in front])
    hor=lambda a: np.linalg.norm(a[:,:2],axis=1)
    if wait and len(front):
        for key,mask in (("before_hold",front_t<wait["sim_s"]),("during_hold",front_t>=wait["sim_s"])):
            tt,ta=front_t[mask],tags[mask]
            est=corrected(tt)
            out["front"][key]=dict(count=len(ta), tag_vs_return_base_median_xy_m=float(med(hor(ta-est))),
                tag_minus_return_base_median_enu_m=med(ta-est).tolist(), tag_vs_truth_median_xy_m=float(med(hor(ta-g(tt)))),
                ev_minus_truth_median_enu_m=med(v(tt)-g(tt)).tolist(), ekf_minus_truth_median_enu_m=med(l(tt)-g(tt)).tolist(),
                reprojection_median_px=float(med([max(r["stereo_residual_px"]) for r,ok in zip(front,mask) if ok])),
                residual_over_gate=int((hor(ta-est)>.25).sum()))
    def stats(a,lo,hi):
        return (a["timestamp"]>=lo*1e6)&(a["timestamp"]<hi*1e6)
    for key,lo,hi in (("turn",turn,rt["sim_s"]),("return",rt["sim_s"],exit_["sim_s"])):
        m0=stats(ins,lo,hi); m1=stats(f,lo,hi); mp=stats(p,lo,hi); mv=stats(ev,lo,hi)
        out[key+"_fusion"]=dict(innovation_rejected=int(ins["innovation_rejected"][m0].sum()),
            innovation_rows=int(m0.sum()),fused_rows=int(ins["fused"][m0].sum()),
            ev_flags_true={k:bool(f[k][m1].all()) for k in ("cs_ev_pos","cs_ev_vel","cs_ev_hgt")},
            px4_reset_counters={k:np.unique(p[k][mp]).tolist() for k in ("xy_reset_counter","z_reset_counter","heading_reset_counter")},
            ev_reset_counter=np.unique(ev["reset_counter"][mv]).tolist())
    if wait:
        bridge = [x for x in csv.DictReader((d/"px4_telemetry_sim_transport.csv").open()) if x["event"]=="publish"]
        clock = [x for x in e if x["sim_s"] is not None]
        times = np.interp([int(x["sample_us"]) for x in bridge],
                          [x["wall_us"] for x in clock],[x["sim_s"] for x in clock])
        selected = [r for r,ts in zip(bridge,times) if rt["sim_s"]-8.0<=ts<exit_["sim_s"]]
        src = np.array([[float(x["src_p"+a]) for a in "xyz"] for x in selected])
        dest = np.array([[float(x["p"+a]) for a in "xyz"] for x in selected])
        xm,ym = src.mean(0),dest.mean(0)
        u,_,vt = np.linalg.svd((src-xm).T@(dest-ym))
        r = u@vt
        res = np.linalg.norm((src-xm)@r+ym-dest,axis=1)
        out["source_to_bridge_fit"] = dict(count=len(src), rotation_det=float(np.linalg.det(r)),
             rms_m=float(np.sqrt(np.mean(res**2))), max_m=float(np.max(res)))
    return out

def main():
    cli = argparse.ArgumentParser(description="Compare recorded PX4, VIO, landmarks and Gazebo in survey ENU.")
    cli.add_argument("runs", nargs="+", type=Path)
    args = cli.parse_args()
    print(json.dumps({d.name: investigate(d) for d in args.runs}, indent=2, allow_nan=False))

if __name__ == "__main__":
    main()
