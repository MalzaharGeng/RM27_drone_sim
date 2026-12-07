"""Audit candidate startup yaw, keyframe geometry and the final VIBA2 commit."""
import argparse
import csv
import json
import math
from pathlib import Path
import re


def js(path):
    if path.is_file():
        return [json.loads(line) for line in path.read_text().splitlines()]
    return []


def csv_rows(path):
    if path.is_file():
        with path.open() as f:
            return list(csv.DictReader(f))
    return []


def audit(directory):
    d=directory
    timeline=js(d/"timeline.jsonl")
    start=next((r for r in timeline if r["event"]=="viba2_yaw_sweep_started"),None)
    center=next((r for r in timeline if r["event"]=="viba2_yaw_sweep_centered"),None)
    commit=next((r for r in csv_rows(d/"orb_init_metrics.csv") if r["stage"]=="2" and r["completed"]=="1"),None)
    phases={r["phase"]:r["sim_s"] for r in timeline if r["event"]=="stage"}
    geometry=[]
    pattern=re.compile(r"\[RM27_VIBA2_EXCITATION\] kf=(\d+) sim_s=(\S+) keyframes=(\d+) ratio=(\S+) qualified=([01])")
    for line in (d/"vio.log").read_text().splitlines():
        m=pattern.search(line)
        if m:
            geometry.append(dict(keyframe=int(m[1]),sim_s=float(m[2]),keyframes=int(m[3]),
                                 ratio=float(m[4]),qualified=bool(int(m[5]))))
    entry=next((x for x in geometry if x["qualified"]),None)
    truth=csv_rows(d/"truth.csv")
    def yaw(row):
        w,x,y,z=[float(row["q"+v]) for v in "wxyz"]
        return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
    yaw_span=None
    if start:
        before_end=center["sim_s"] if center else phases.get("WITHDRAW",start["sim_s"])
        seq=[yaw(r) for r in truth if start["sim_s"]<=int(r["sim_us"])*1e-6<=before_end]
        if seq:
            unwrapped=[math.remainder(v-seq[0],math.tau) for v in seq]
            yaw_span=math.degrees(max(unwrapped)-min(unwrapped))
    seen_commit=(entry is not None and commit is not None
                 and entry["sim_s"]<=float(commit["end_kf_sensor_time"])+.002)
    record=d/"orb_input_recording"
    complete=record/"complete.txt"
    return dict(run=d.name,yaw_sweep_start=start,observed_center=center,truth_yaw_span_deg=yaw_span,
                geometry_checks=geometry,qualifying_keyframe=entry,viba2=commit,
                qualified_before_viba2=seen_commit,
                centered_before_position_request=(center is not None and
                    center["sim_s"]<=phases.get("POSITION_REQUEST",-math.inf)),
                input_recording_frames=int(complete.read_text()) if complete.is_file() else None,
                input_recording_error=(record/"error.txt").is_file())


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("directory",type=Path)
    p.add_argument("--require-qualified",action="store_true")
    a=p.parse_args()
    result=audit(a.directory)
    print(json.dumps(result,indent=2,allow_nan=False))
    if a.require_qualified and not (result["qualified_before_viba2"] and result["centered_before_position_request"]
           and (result["truth_yaw_span_deg"] or 0)>0):
        raise SystemExit(1)
