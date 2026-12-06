"""Run controlled per-frame ORB-SLAM3 comparison on a captured sortie."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np

from probe_board_stereo import WORLD, MODEL, truth_at
from atlas_library_check import LIB

HERE = Path(__file__).resolve().parent
EXP = HERE.parent
ORB = Path.home()/"ORB_SLAM3"
VOC = ORB/"Vocabulary/ORBvoc.txt"
BUILT = HERE/"build/net_replay"
NAMES = ("net", "net_repeat", "hidden")


def digest(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def read_table(path):
    return np.genfromtxt(path, delimiter=",", names=True, encoding="utf-8", dtype=None)


def score(d, start, status):
    path = d/"frames.csv"
    if status or not path.is_file():
        return dict(status="REPLAY_FAILED", exit_code=status)
    a = read_table(path)
    prefix = a[a["phase"]=="prefix"]
    g = a[a["phase"]=="ground"]
    if len(g)<2 or len(prefix)<2:
        return dict(status="MISSING_WINDOW")
    same = (g["map_id"]==prefix[-1]["map_id"]) & (g["ref_epoch"]==prefix[-1]["ref_epoch"])
    usable = (g["valid"]==1) & (g["state"]==2) & (g["ba2"]==1) & (g["vel_valid"]==1) & same
    gap = np.diff(g["sim_s"]).max()
    if g["sim_s"][0]-start>.1 or g["sim_s"][-1]<start+60 or gap>.1:
        return dict(status="INCOMPLETE_COVERAGE", frames=len(g), sample_span_s=float(np.ptp(g["sim_s"])),
                    max_gap_s=float(gap))
    p0 = np.array([prefix[-1]["p_"+c] for c in "xyz"])
    dpos = np.column_stack([g["p_"+c] for c in "xyz"])-p0
    gravity = np.array([prefix[-1]["g_"+c] for c in "xyz"])
    magnitude = np.linalg.norm(gravity)
    if not (prefix[-1]["valid"] and prefix[-1]["ba2"] and np.all(np.isfinite(p0)) and 9.<magnitude<10.5):
        return dict(status="PREFIX_NOT_MATURE", frames=len(g))
    down = gravity/magnitude
    up = -dpos@down
    horizontal = np.linalg.norm(dpos + up[:,None]*down,axis=1)
    t = g["sim_s"]-start
    local = read_table(d/"local_map.csv") if (d/"local_map.csv").is_file() else None
    inliers = {}
    if local is not None and len(np.atleast_1d(local)):
        lt = local["t"]-start
        for end in (10,30,60):
            keep = (lt>=0)&(lt<=end)&(local["state"]==2)
            if np.any(keep):
                inliers[str(end)] = {"samples":int(sum(keep)),
                                      "map_inliers_median":float(np.median(local["map_inliers"][keep])),
                                      "opt_inliers_median":float(np.median(local["opt_inliers"][keep]))}
    table = {}
    for end in (10,30,60):
        mask = (t<=end+.05)&usable&np.isfinite(up)&np.isfinite(horizontal)
        candidate = np.flatnonzero(mask)
        table[str(end)] = (dict(max_abs_up_m=float(np.max(abs(up[mask]))), max_xy_m=float(np.max(horizontal[mask])),
                                end_up_m=float(up[candidate[-1]]), end_xy_m=float(horizontal[candidate[-1]]),
                                last_valid_elapsed_s=float(t[candidate[-1]]),
                                tracked_points_median=float(np.median(g["tracked_points"][mask])),
                                tracking_inliers_median=float(np.median(g["tracking_inliers"][mask])))
                           if len(candidate) else {})
    with (d/"drift.csv").open("w") as f:
        writer=csv.writer(f)
        writer.writerow(["elapsed_s","valid_same_epoch","up_m","horizontal_m","associated_points"])
        writer.writerows(zip(t,usable,up,horizontal,g["tracked_points"]))
    lost = np.flatnonzero(~usable)
    return dict(status="COMPLETE" if not len(lost) else "TRACKING_OR_REFERENCE_LOST",
                frames=len(g), prefix_frames=len(prefix), prefix_ba2=int(prefix[-1]["ba2"]),
                prefix_map_id=int(prefix[-1]["map_id"]), prefix_ref_epoch=int(prefix[-1]["ref_epoch"]),
                prefix_position_m=p0.tolist(), coverage_s=float(t[-1]), usable_fraction=float(np.mean(usable)),
                first_unusable_s=float(t[lost[0]]) if len(lost) else None, inliers=inliers, windows=table)


def check_visual_only(a, b):
    import xml.etree.ElementTree as ET
    root=lambda d: ET.parse(d/"probe.sdf").getroot()
    static_a, static_b = root(a), root(b)
    link = static_a.find("world/model[@name='arena_safety_net']/link")
    for visual in link.findall("visual"):
        link.remove(visual)
    if ET.tostring(static_a) != ET.tostring(static_b):
        raise ValueError("pictures are from unequal scene configurations")
    for side in ("left","right"):
        if digest(a/f"fixed_ground_{side}.png") == digest(b/f"fixed_ground_{side}.png"):
            raise ValueError(f"fence visual changed neither view ({side})")


def run_capture(args):
    from pyulog import ULog
    src = args.run.resolve()
    out = args.output.resolve()
    rec = src/"recording"
    profiles = json.loads((src/"outbound_profile.json").read_text())
    if not profiles.get("ground_observation",{}).get("record_inputs") or not (rec/"complete.txt").exists():
        raise ValueError("use a finalized ground recording from the unchanged VIO node")
    events = [json.loads(s) for s in (src/"ground_observation.jsonl").read_text().splitlines()]
    if not any(e["event"]=="OBSERVATION_COMPLETE" for e in events):
        raise ValueError("missing completed 60 s stationary acquisition")
    log, = list((src/"px4/log").rglob("*.ulg"))
    statuses = ULog(str(log),["vehicle_status"]).get_dataset("vehicle_status").data
    states = statuses["arming_state"]
    ix = np.flatnonzero((states[:-1]==2)&(states[1:]==1))+1
    if len(ix)!=1:
        raise ValueError("expected one confirmed disarm")
    disarm = int(statuses["timestamp"][ix[0]])
    stamps = read_table(rec/"stereo.csv")["timestamp"]
    candidates = stamps[stamps >= (disarm+1_000_000)/1e6]
    if len(candidates)<2 or stamps[-1]<candidates[0]+60.:
        raise ValueError("insufficient recorded stereo/IMU after the fixed pose switch")
    start = float(candidates[0])
    pose_us = round(start*1e6)
    out.mkdir(parents=True, exist_ok=False)
    observation_id = src.name
    imu=read_table(rec/"imu.csv")
    ground_imu=imu[(imu["timestamp"]>=start)&(imu["timestamp"]<=start+60)]
    if len(ground_imu)<60*100:
        raise ValueError("recorded ground IMU coverage too sparse")
    summary={key:dict(mean=float(np.mean(ground_imu[key])), rms_about_mean=float(np.std(ground_imu[key])))
             for key in ("ax","ay","az","gx","gy","gz")}
    truth=read_table(src/"truth.csv")
    rest=truth[(truth["sim_us"]>=pose_us)&(truth["sim_us"]<=pose_us+60_000_000)]
    if not len(rest) or rest["sim_us"][-1]<pose_us+59_900_000:
        raise ValueError("missing stationary truth coverage for the paired inputs")
    motion=np.sqrt(sum((rest[k]-rest[k][0])**2 for k in "xyz"))
    orientation=np.column_stack([rest["q"+k] for k in "xyzw"])
    heading_change=np.rad2deg(2*np.arccos(np.clip(abs(orientation@orientation[0]),0,1)))
    config = dict(source=observation_id, disarm_us=disarm, fixed_pose_us=pose_us,
                  stationary_pose_enu_xyz_rpy=truth_at(src, pose_us), branch_duration_s=60,
                  input_prefix_stereo="same recorded images until switch",
                  input_imu="same recorded IMU at all timestamps",
                  pose_policy="fixed at the recorded pose; no controller in replay",
                  source_outbound_verdict=json.loads((src/"outbound_audit.json").read_text())["verdict"],
                  source_truth_max_displacement_m=float(max(motion)),
                  source_truth_max_attitude_change_deg=float(max(heading_change)),
                  ground_imu_samples=len(ground_imu), ground_imu_statistics=summary,
                  pace=args.pace)
    with (out/"inputs.sha256").open("w") as f:
        subprocess.run(["sha256sum", str(WORLD), str(MODEL), str(rec/"stereo.csv"), str(rec/"imu.csv"),
                        str(rec/"settings.yaml"), str(VOC), str(LIB)], stdout=f, check=True)
    (out/"fixture.json").write_text(json.dumps(config,indent=2)+"\n")
    original, hidden = out/"original_frames", out/"hidden_frames"
    for render, extra in ((original, []), (hidden, ["--without-net", str(original)])):
        cmd=[sys.executable,str(HERE/"probe_board_stereo.py"),str(render),"--pose-run",str(src),"--pose-us",str(pose_us),*extra]
        with (out/(render.name+".log")).open("w") as f:
            subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT, check=True, timeout=90)
    check_visual_only(original, hidden)
    return replay_all(rec,out,original,hidden,start,config,args.pace)


def replay_all(rec,out,original,hidden,start,config,pace):
    subprocess.run(["sha256sum","--strict","-c",str(BUILT/"inputs.sha256")],check=True)
    cpus=sorted(os.sched_getaffinity(0))
    if len(cpus)<12:
        raise ValueError("fixture needs three four-core isolated replay groups")

    def replay(index,name):
        stim = hidden if name=="hidden" else original
        d = out/name
        d.mkdir()
        env=os.environ.copy()
        env["LD_PRELOAD"]=str(LIB)
        env["HAR_LOCAL_MAP_TRACE"]=str(d/"local_map.csv")
        env["ORB_INIT_METRICS"]=str(d/"initialization.csv")
        cmd=["taskset","-c",",".join(str(c) for c in cpus[index*4:(index+1)*4]),str(BUILT/"net_replay"),
             str(VOC),str(rec),*(str(stim/f"fixed_ground_{s}.png") for s in ("left","right")),
             repr(start),str(d),repr(pace)]
        with (d/"replay.log").open("w") as f:
            try:
                rc=subprocess.run(cmd,env=env,cwd=d,stdout=f,stderr=subprocess.STDOUT,timeout=300).returncode
            except subprocess.TimeoutExpired:
                rc=124
        return name, score(d,start,rc)
    with ThreadPoolExecutor(max_workers=len(NAMES)) as pool:
        result=dict(pool.map(lambda x:replay(*x),enumerate(NAMES)))
    complete = all(x["status"]=="COMPLETE" for x in result.values())
    comparisons = {"all_branches_covered_with_same_epoch": complete}
    if complete:
        poses = [np.array(result[x]["prefix_position_m"]) for x in NAMES]
        mismatch = max(np.linalg.norm(a-b) for a in poses for b in poses)
        comparisons["max_prefix_pose_difference_m"] = float(mismatch)
        for field in ("max_abs_up_m", "max_xy_m"):
            a,b,c=(result[x]["windows"]["60"][field] for x in NAMES)
            comparisons[field+"_AA_abs_difference"] = abs(a-b)
            comparisons[field+"_AB_change_vs_mean_control"] = c-(a+b)/2
    (out/"result.json").write_text(json.dumps({"fixture":config,"replays":result,"comparisons":comparisons},
                                             indent=2,allow_nan=False)+"\n")
    return int(any(row["status"] not in ("COMPLETE","TRACKING_OR_REFERENCE_LOST") for row in result.values()))


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("run",type=Path)
    ap.add_argument("output",type=Path)
    ap.add_argument("--pace",type=float,default=1.0,help="sensor seconds per wall second")
    return run_capture(ap.parse_args())


if __name__=="__main__":
    raise SystemExit(main())
