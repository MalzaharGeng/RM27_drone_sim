"""Audit real front/down control transitions against the SITL recordings."""
import argparse
import bisect
import csv
import json
import math
from pathlib import Path
import statistics

from continuous_audit import PAD, audit, read_events

def dual_audit(directory):
    baseline=audit(directory)
    timeline=read_events(directory,"timeline.jsonl")
    feedback=read_events(directory,"feedback.jsonl")
    front={r["exposure_us"]:r for r in read_events(directory,"return_front_tag.jsonl")}
    down={r["exposure_us"]:r for r in read_events(directory,"down_tag_quality.jsonl")}
    steer=[r for r in feedback if r["event"]=="front_tag_setpoint"]
    flare=[r for r in feedback if r["event"]=="down_tag_flare_setpoint"]
    phase=baseline["phases"]
    down_start=phase.get("TAG_DESCEND",{})
    contact=next((r for r in timeline if r["event"]=="planned_hpad_contact"),{})
    stamps=[r["exposure_us"] for r in steer]
    front_capture=[front[t] for t in stamps if t in front]
    onset=next((r for r in timeline if r["event"]=="front_tag_takeover"),{})
    end_front=steer[-1] if steer else {}
    down_capture=down.get(down_start.get("exposure_us"),{})
    paired_observation=bool(front_capture and down_capture and
                         (front_capture[-1]["origin"],front_capture[-1]["epoch"]) ==
                         (down_capture["origin"],down_capture["epoch"]))
    actual_dual_tag=bool(onset and len(set(stamps))>=4 and len(front_capture)==len(stamps)
                     and down_start.get("id")==0 and paired_observation
                     and end_front["sim_s"]<down_start["sim_s"]
                     and down_start["last_front_exposure_us"]==end_front["exposure_us"])
    truth_file=directory/"truth.csv"
    data=list(csv.DictReader(truth_file.open())) if truth_file.is_file() else []
    times=[int(r["sim_us"]) for r in data]
    def point_at(t):
        if t is None or not times:
            return None
        i=bisect.bisect_left(times,t)
        index=min(range(max(0,i-1),min(len(times),i+1)), key=lambda k:abs(t-times[k]))
        if abs(t-times[index])>100_000:
            return None
        return tuple(float(data[index][axis]) for axis in "xyz")
    front_error=[math.dist(q[:2],r["xyz"][:2]) for r in front_capture
                 if (q:=point_at(r["exposure_us"])) is not None]
    touch=point_at(round(contact["sim_s"]*1e6)) if contact else None
    final=baseline["final_truth_enu"]
    return dict(verdict="PASS" if actual_dual_tag and baseline["verdict"]=="PASS" else "NOT_PASSED",
        checked_dual_tag=actual_dual_tag, pair_same_camera_reference=paired_observation,
        front_takeover=onset or None, front_frames_in_control=len(set(stamps)),
        last_front_setpoint=end_front or None,
        front_median_error_vs_truth_m=statistics.median(front_error) if front_error else None,
        down_takeover=down_start or None, down_flare_live_setpoints=len(flare),
        last_down_flare_setpoint=flare[-1] if flare else None, planned_contact_truth_enu=touch,
        final_body_center_truth_enu=final,
        final_body_error_enu_m=[a-b for a,b in zip(final,PAD)] if final else None,
        continuous=baseline)

if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("directory",type=Path)
    d=cli.parse_args().directory.resolve()
    result=dual_audit(d)
    with (d/"dual_tag_audit.json").open("x") as out:
        json.dump(result,out,indent=2,allow_nan=False)
        out.write("\n")
