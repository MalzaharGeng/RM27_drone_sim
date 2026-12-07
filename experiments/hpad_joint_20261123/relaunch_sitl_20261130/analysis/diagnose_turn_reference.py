"""Offline alignment of the f04 turn's independent floor, VIO and PX4 references."""
import argparse
import csv
import json
import math
from pathlib import Path
import re

import numpy as np
from pyulog import ULog


def rows(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def events(path):
    with path.open() as f:
        return list(map(json.loads, f))


def vec(rs, names):
    return np.array([[float(r[k]) for k in names.split()] for r in rs])


def norm(v):
    return np.linalg.norm(v, axis=-1)


def interp(t, ts, data):
    # Callers check source coverage; never approximate with message receipt times.
    t = np.asarray(t)
    if t.min() < ts[0] or t.max() > ts[-1]:
        raise ValueError("time window outside input coverage")
    return np.stack([np.interp(t, ts, data[:, i]) for i in range(data.shape[1])], axis=-1)


def down_dir_body(q):
    q = q / norm(q)[:, None]
    w,x,y,z = q.T
    return np.stack((2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)), axis=-1)


def rigid_bridge_fit(source_pos, source_vel, out_pos, out_vel):
    a, b = source_pos-source_pos.mean(axis=0), out_pos-out_pos.mean(axis=0)
    u, _, v = np.linalg.svd(a.T @ b + source_vel.T @ out_vel)
    parity = np.diag((1, 1, np.linalg.det(u @ v)))
    rot = u @ parity @ v
    return dict(max_position_residual_m=float(max(norm(a @ rot-b))),
                max_velocity_residual_m_s=float(max(norm(source_vel @ rot-out_vel))))


def summarize(d):
    timeline = events(d/"timeline.jsonl")
    phase = next(r for r in timeline if r["event"]=="stage" and r["phase"]=="TURN_HPAD")
    lo = phase["sim_s"]
    end = next(r for r in timeline if (r.get("first_failure") or {}).get("phase")=="TURN_HPAD"
               or r["event"]=="stage" and r["phase"]=="RETURN_ROUTE")
    hi = end["sim_s"]
    registration = next(r for r in timeline if r["event"]=="hpad_position_frame_registered")
    yaw = registration["yaw_delta"]
    c,s = math.cos(yaw),math.sin(yaw)
    ned_to_enu = np.array([[-s,c,0],[c,s,0],[0,0,-1]])
    raw_publish = {int(r["sample_us"]):r for r in rows(d/"px4_telemetry_sim_transport.csv")
                   if r["event"]=="publish"}
    pairs = []
    for r in rows(d/"vio_gate_snapshot.csv"):
        sp = int(r["sample_us"])
        t = int(r["src_sim_us"])
        if sp in raw_publish and lo <= t/1e6 <= hi:
            if t + int(r["map_offset_us"]) != sp:
                raise ValueError(f"inconsistent clock mapping for {sp}")
            pairs.append((r,raw_publish[sp]))
    q, ev = map(list, zip(*pairs, strict=True))
    vt = vec(q,"src_sim_us")[:,0]/1e6
    truth = rows(d/"truth.csv")
    tt = vec(truth,"sim_us")[:,0]/1e6
    tp = vec(truth,"x y z")
    tq = vec(truth,"qw qx qy qz")
    xyz0 = interp(lo,tt,tp)
    # Truth velocity as a centered difference, robust to recorder cadence.
    true_v = lambda ts: (interp(np.asarray(ts)+.06,tt,tp)-interp(np.asarray(ts)-.06,tt,tp))/.12
    true_p = interp(vt,tt,tp)
    ep = vec(ev,"px py pz") @ ned_to_enu.T
    vp = vec(ev,"vx vy vz") @ ned_to_enu.T
    env = vec(ev,"px py pz vx vy vz").astype(np.float32)
    odom_keys = ["vehicle_visual_odometry","vehicle_local_position","vehicle_attitude",
                 "estimator_aid_src_ev_pos","estimator_aid_src_ev_hgt","estimator_status_flags"]
    logs=list((d/"px4").rglob("*.ulg"))
    if len(logs)!=1:
        raise ValueError("need the single closed PX4 ULog")
    u = ULog(str(logs[0]), odom_keys)
    tables={r.name:r.data for r in u.data_list if r.multi_id==0}
    uev=tables["vehicle_visual_odometry"]
    uev_state=np.stack([uev[f"{field}[{i}]"] for field in ("position","velocity") for i in range(3)],axis=-1)
    uev_row={tuple(row):i for i,row in enumerate(uev_state)}
    received=[uev_row.get(tuple(row)) for row in env]
    pos=tables["vehicle_local_position"]
    pt=pos["timestamp_sample"]*1e-6
    pp=np.stack([pos[k] for k in "xyz"],axis=-1) @ ned_to_enu.T
    pv=np.stack([pos[k] for k in ("vx","vy","vz")],axis=-1) @ ned_to_enu.T
    turn=[r for r in events(d/"feedback.jsonl") if r["event"]=="return_turn"]
    frames={int(r["frame"]):r for r in rows(d/"vio_local_map.csv")}
    rej=[]
    for l in (d/"vio.log").read_text().splitlines():
        m=re.search(r"rejected mature keyframe update kf=(\d+) kf_sim_s=(\S+) position_correction_m=(\S+)",l)
        if m:
            rej.append(dict(keyframe_id=int(m[1]), keyframe_sim_s=float(m[2]), candidate_correction_m=float(m[3])))
    down=[r for r in events(d/"turn_down_hold.jsonl") if lo<=r["exposure_us"]*1e-6<=hi]
    dt=np.array([r["exposure_us"]*1e-6 for r in down])
    off=np.array([(*r["offset_enu_m"],r["height_change_m"]) for r in down])
    ref=down[0]["reference_us"]*1e-6
    drift_floor=off-interp(dt,tt,tp)+interp(ref,tt,tp)
    tid0=vt[0]
    pdiff=(ep-ep[0])-(true_p-true_p[0])
    pv_err=vp-true_v(vt)
    bad_velocity=norm(pv_err[:,:2])>=.08
    i0=next((i for i,k in enumerate(vt) if
             k+.20<=vt[-1] and bad_velocity[i:np.searchsorted(vt,k+.20)+1].all()),None)
    be=np.stack((.5*(vp[1:]+vp[:-1])*np.diff(vt)[:,None],ep[1:]-ep[:-1]),axis=0)
    prefix_integrals=np.vstack([np.zeros(3),np.cumsum(be[0],axis=0)])
    fq=vec(ev,"qw qx qy qz")
    b_down_true=down_dir_body(interp(vt,tt,tq))*np.array([-1.,1.,1.])
    b_down_ev=down_dir_body(fq)
    tilt_diff=np.degrees(np.arccos(np.clip((b_down_true*b_down_ev).sum(axis=1),-1,1)))
    fused={}
    for sensor in ("ev_pos","ev_hgt"):
        topic=tables.get("estimator_aid_src_"+sensor)
        if topic is not None:
            sl=(topic["timestamp"]>=lo*1e6)&(topic["timestamp"]<=hi*1e6)
            fused[sensor]=dict(records=int(sl.sum()), fused=int(topic["fused"][sl].sum()),
                               innovation_rejected=int(topic["innovation_rejected"][sl].sum()))
    flags=tables["estimator_status_flags"]
    flag_time=flags["timestamp"]
    events_in_turn=(flag_time>=lo*1e6)&(flag_time<=hi*1e6)
    flag_state=dict(rows=int(events_in_turn.sum()), ev_velocity_true=int(flags["cs_ev_vel"][events_in_turn].sum()))
    marks = [lo,126.,129.636,132.624,135.,137.,138.204,139.9,hi]
    marks=sorted({t for t in marks if lo<=t<=hi})
    seq=[]
    tracking_intervals=[]
    ftime = np.array([float(r["t"]) for r in frames.values()])
    inliers = np.array([int(r["map_inliers"]) for r in frames.values()])
    for begin,stop in ((lo,lo+2.),(lo+5.,lo+8.),(hi-4.,hi),(hi-1.,hi)):
        begin,stop=max(begin,lo),min(stop,hi)
        selected=(ftime>=begin)&(ftime<stop)
        if selected.any():
            tracking_intervals.append(dict(sim_window_s=[begin,stop],
                                           median_inliers=float(np.median(inliers[selected])),
                                           frames=int(selected.sum())))
    for t in marks:
        i=int(np.abs(vt-t).argmin())
        j=int(np.abs(dt-t).argmin())
        ctrl=min(turn,key=lambda r:abs(r["sim_s"]-t))
        fr=frames.get(int(q[i]["frame_id"]),{})
        seq.append(dict(request_sim_s=t,ev_exposure_sim_s=float(vt[i]),
                        ev_sample_us=int(q[i]["sample_us"]),
                        ev_position_error_enu_m=pdiff[i].tolist(),
                        ev_velocity_enu_m_s=vp[i].tolist(),truth_velocity_at_ev_enu_m_s=true_v(vt[i]).tolist(),
                        px4_velocity_at_ev_enu_m_s=interp(vt[i],pt,pv).tolist(),
                        px4_position_error_enu_m=(interp(vt[i],pt,pp)-interp(tid0,pt,pp)-true_p[i]+true_p[0]).tolist(),
                        floor_exposure_sim_s=float(dt[j]),floor_error_enu_m=drift_floor[j].tolist(),
                        floor_drift_enu_m=off[j].tolist(),
                        tracking=dict((k,fr.get(k)) for k in ("pose_opt","map_updated","map_inliers","opt_translation_m")),
                        ev_roll_pitch_difference_deg=float(tilt_diff[i]),
                        controller_correction_ned_m=ctrl["correction_ned"]))
    ids=lambda names:sorted({tuple(r[k] for k in names.split()) for r in q})
    cam_ned = np.array(turn[-1]["camera_velocity_ned"]) if turn[-1]["camera_velocity_ned"] is not None else None
    return dict(run=d.name,turn_sim_s=[lo,hi],failure=end.get("first_failure"),
                ulog=str(logs[0]),truth_origin_enu=xyz0.tolist(),
                pairs=len(vt),received_exact_float32=sum(r is not None for r in received),
                ev_horizontal_velocity_error_first_sustained_8cms_sim_s=None if i0 is None else float(vt[i0]),
                source_identities=ids("map_id initial_kf_id ref_epoch clock_epoch"),
                output_reset_counters=sorted({r["reset_counter"] for r in ev}),
                bridge_rigid_fit=rigid_bridge_fit(vec(q,"src_px src_py src_pz"),
                    vec(q,"src_vx src_vy src_vz"),ep,vp),
                tracking_intervals=tracking_intervals,
                source_transform_variants=len(ids("map_qw map_qx map_qy map_qz map_tx map_ty map_tz")),
                native_exposure_dt_ms_range=(1000*float(min(np.diff(vt))),1000*float(max(np.diff(vt)))),
                imu_count_range=[int(min(int(r["imu_count"]) for r in q)),int(max(int(r["imu_count"]) for r in q))],
                source_ev_largest_increment_velocity_residual_m=float(max(norm(be[1]-be[0]))),
                ev_integrated_velocity_enu_m=prefix_integrals[-1].tolist(),
                ev_total_displacement_enu_m=(ep[-1]-ep[0]).tolist(),
                truth_total_displacement_enu_m=(true_p[-1]-true_p[0]).tolist(),
                floor_error_horizontal_rms_m=float(np.sqrt(np.mean(norm(drift_floor[:,:2])**2))),
                floor_error_horizontal_max_m=float(max(norm(drift_floor[:,:2]))), ev_fusion=fused,
                px4_turn_estimator_flags=flag_state,
                first_local_ba_reject=next((r for r in rej if lo<=r["keyframe_sim_s"]<=hi),None),
                local_ba_rejects_during_turn=sum(lo<=r["keyframe_sim_s"]<=hi for r in rej),
                first_last_turn_correction_ned_m=[turn[0]["correction_ned"],turn[-1]["correction_ned"]],
                controller_last_floor_velocity_enu_m_s=(cam_ned @ ned_to_enu.T).tolist() if cam_ned is not None else None,
                marks=seq)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("run",type=Path)
    print(json.dumps(summarize(p.parse_args().run),indent=2,allow_nan=False))
