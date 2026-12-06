"""Read-only alignment of PX4 EV delay, DDS/VIO, and stereo freshness evidence."""
import bisect
import csv
import json
from pathlib import Path
import sys

import numpy as np
from pyulog import ULog


def dataset(log,name):
    return next((d.data for d in log.data_list if d.name==name and d.multi_id==0), {})


def analyse(path):
    log=ULog(str(next(path.rglob("*.ulg"))))
    rows=lambda f: [json.loads(x) for x in (path/f).read_text().splitlines() if x] if (path/f).exists() else []
    f=dataset(log,"estimator_status_flags")
    ev=dataset(log,"vehicle_visual_odometry")
    h=dataset(log,"estimator_aid_src_ev_hgt")
    lp=dataset(log,"vehicle_local_position")
    feedback=rows("feedback.jsonl")
    timeline=rows("timeline.jsonl")
    delivery=rows("stereo_delivery.jsonl")
    stereo=[r for r in feedback if r["event"]=="stereo"]
    receive=[r for r in feedback if r["event"]=="vision"]
    first=lambda rows,test: next((x for x in rows if test(x)),None)
    viba=first(timeline,lambda x:x["event"]=="viba2")
    withdraw=first(timeline,lambda x:x["event"]=="stage" and x["phase"] in ("WITHDRAW","HUMAN_STOP"))
    bridge_fault=first(feedback,lambda x:x["event"]=="vio" and x["health"].get("airborne_fault"))
    fusion=[]
    live=False
    off_index=None
    for i,t in enumerate(f.get("timestamp",[])):
        current=all(f[k][i] for k in ("cs_ev_pos","cs_ev_vel","cs_ev_hgt"))
        if current != live:
            fusion.append({"time_s":int(t)/1e6,"horizon_s":int(f["timestamp_sample"][i])/1e6,"all_three":current})
            if not current and off_index is None:
                off_index=i
            live=current
    res=[]
    for i,t in enumerate(lp.get("timestamp",[])):
        keys=[k for k in lp if k.endswith("reset_counter")]
        if i and any(lp[k][i]!=lp[k][i-1] for k in keys):
            res.append(dict(time_s=int(t)/1e6,counters={k:[int(lp[k][i-1]),int(lp[k][i])] for k in keys
                                                      if lp[k][i]!=lp[k][i-1]}))
    rows_ev=[]
    if off_index is not None and ev and h:
        td=int(f["timestamp"][off_index])
        horizon=int(f["timestamp_sample"][off_index])
        delay=round(log.initial_parameters["EKF2_EV_DELAY"]*1000)
        dt_half=4000
        prior_fuse=[int(h["timestamp_sample"][i]) for i,t in enumerate(h["timestamp"])
                     if t<td and h["fused"][i]]
        for t,s in zip(ev["timestamp"],ev["timestamp_sample"]):
            t,s=int(t),int(s)
            if td-520000<t<=td+160000:
                # Approximate eligibility at arrival using the observed delayed
                # horizon. A future sample waits in the existing ring buffer.
                horizon_at_rx=t-(td-horizon)
                ages=[horizon_at_rx-(s-delay_us-dt_half) for delay_us in (delay,0)]
                def state(age):
                    return "future_wait" if age<0 else ("expired" if age>=100000 else "eligible")
                rows_ev.append(dict(ulog_receive_s=t/1e6,sample_s=s/1e6,age_at_receive_ms=(t-s)/1000,
                                    old_horizon_age_ms=ages[0]/1000,zero_delay_horizon_age_ms=ages[1]/1000,
                                    at_arrival=[state(a) for a in ages]))
        timing=dict(first_loss_sim_s=td/1e6,delayed_horizon_sim_s=horizon/1e6,
                    last_fused_sample_s=prior_fuse[-1]/1e6 if prior_fuse else None,
                    elapsed_since_last_fused_sample_ms=(horizon-prior_fuse[-1])/1000 if prior_fuse else None,
                    ekf2_ev_delay_ms=delay/1000,ring_buffer_max_age_ms=100,observations=rows_ev,
                    vision_rejected_by_innovation=[bool(h["innovation_rejected"][i])
                        for i,t in enumerate(h["timestamp"]) if td-500000<t<td+500000])
    else:
        timing={}
    target=(withdraw or {}).get("sim_s")
    around={}
    if target is not None:
        a,b=target-.30,target+.18
        raw=path/"native_stereo_rx.csv"
        traj=path/"stereo_trajectory_tum.txt"
        around["native_camera"]=[{k:int(r[k]) if k!="eye" else r[k] for k in r}
                                 for r in csv.DictReader(raw.open())
                                 if a<=int(r["source_sim_us"])/1e6<=b] if raw.is_file() else []
        stamp_value=lambda line: float(line.split()[0])
        around["tracker_exposures_s"]=[stamp_value(line) for line in traj.read_text().splitlines() if line
                                      and not line.startswith("#") and a<=stamp_value(line)<=b] if traj.is_file() else []
        around["pose_delivery"]=[r for r in delivery if r["sim_s"] is not None and a<=r["sim_s"]<=b]
        around["consumed_pose"]=[r for r in stereo if a<=r["sim_s"]<=b]
        around["guard"]=[r for r in timeline if r["event"]=="guard" and a<=r["sim_s"]<=b]
    publishes=path/"px4_telemetry_sim_transport.csv"
    join=[]
    if publishes.exists() and ev and len(ev["timestamp"]):
        raw={int(r["sample_us"]):r for r in csv.DictReader(publishes.open()) if r["event"]=="publish"}
        lo,hi=(fusion[0]["time_s"],timing.get("first_loss_sim_s",fusion[0]["time_s"])+.42) if fusion else (0,0)
        for r in receive:
            if r["sim_s"] is None or not lo-.25<=r["sim_s"]<=hi:
                continue
            pub=raw.get(r["sample_us"])
            if not pub:
                continue
            i=bisect.bisect_left(ev["timestamp"],round(r["sim_s"]*1e6))
            choices=[j for j in (i-1,i,i+1) if 0<=j<len(ev["timestamp"])]
            idx=min(choices,key=lambda j:abs(int(ev["timestamp"][j])-r["sim_s"]*1e6))
            epos=[float(ev[f"position[{j}]"][idx]) for j in range(3)]
            if max(abs(a-b) for a,b in zip(r["ned"],epos))>1e-5:
                continue
            join.append(dict(sim_s=r["sim_s"],publish_wall_us=int(pub["system_us"]),
                             callback_wall_us=r["wall_us"],camera_source_wall_us=r["sample_us"],
                             ulog_rx_s=int(ev["timestamp"][idx])/1e6,
                             ulog_sample_s=int(ev["timestamp_sample"][idx])/1e6))
    return dict(viba2=viba,fusion_changes=fusion,local_reference_changes=res,bridge_airborne_fault=bridge_fault,
                controller_withdrawal=withdraw,ev_timing=timing,dds_ulog_aligned_samples=join,
                stereo_at_withdrawal=around)

if __name__=="__main__":
    print(json.dumps(analyse(Path(sys.argv[1])),indent=2,allow_nan=False))
