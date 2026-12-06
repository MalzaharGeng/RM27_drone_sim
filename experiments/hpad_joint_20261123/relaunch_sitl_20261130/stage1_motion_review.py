"""Align the retained stage-one route tracking samples with independent truth."""
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np

from f04_cruise3 import CruiseRoute


def read(file):
    if not file.exists():
        return []
    return [json.loads(x) for x in file.read_text().splitlines()]


def review(directory):
    route=CruiseRoute.read(directory=directory,snapshot=True)
    raw_truth=list(csv.DictReader((directory/"truth.csv").open()))
    ts=np.array([int(x["sim_us"])*1e-6 for x in raw_truth])
    p=np.array([[float(x[k]) for k in ("x","y","z")] for x in raw_truth])
    v=np.array([[float(x[k]) for k in ("vx","vy","vz")] for x in raw_truth])
    observed=[r for r in read(directory/"feedback.jsonl") if r["event"]=="route_motion"]
    timeline=read(directory/"timeline.jsonl")
    by_name={leg.name:leg for leg in (*route.legs,route.retreat)}
    evidence=[]
    for name,leg in by_name.items():
        rows=[r for r in observed if r["leg"]==name]
        if not rows:
            continue
        started=rows[0]["sim_s"]
        reached=next((r for r in rows if r["passed_endpoint"]),None)
        first_guard=next((r for r in timeline if r["event"]=="route_guard" and r.get("leg")==name),None)
        ended=(first_guard or reached or rows[-1])["sim_s"]
        mask=(ts>=started)&(ts<=ended)
        points=p[mask]
        speeds=v[mask]
        if not len(points):
            continue
        errors=np.array([leg.error(q) for q in points])
        terminal=next((r for r in rows if r["stopping_distance"]>r["remaining"]
                       and r["observed_speed"]>.04),None)
        evidence.append(dict(leg=name,start_sim_s=started,end_sim_s=ended,passed=bool(reached),
            truth_sample_count=len(points),command_peak_along_speed_m_s=max(abs(r["speed"]) for r in rows),
            truth_peak_horizontal_speed_m_s=float(np.nanmax(np.linalg.norm(speeds[:,:2],axis=1))),
            truth_peak_vertical_speed_m_s=float(np.nanmax(abs(speeds[:,2]))),
            truth_peak_enu_height_m=float(np.max(points[:,2])),truth_end_enu=points[-1].tolist(),
            end_truth_speed_m_s=float(np.linalg.norm(speeds[-1])),
            truth_vertical_sweep_deviation_m=float(max(errors[:,1])),
            truth_horizontal_sweep_deviation_m=float(max(errors[:,0])),
            first_measured_speed_brake_s=terminal["sim_s"] if terminal else None,
            horizontal_tracking_limit_m=leg.limit,vertical_tracking_limit_m=leg.vertical_limit))
    return dict(segments=evidence,
                failure=next((r.get("first_failure") for r in timeline if r["event"]=="stage"
                              and r["phase"]=="WITHDRAW"),None),
                scope="truth aligned by recorded simulation time, independent of controller inputs")


if __name__=="__main__":
    print(json.dumps(review(Path(sys.argv[1])),indent=2,allow_nan=False))
