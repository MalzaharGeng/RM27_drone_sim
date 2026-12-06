"""Offline comparison of airborne pressure altitude to synchronized Gazebo truth."""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np


def compare(d):
    events=[json.loads(x) for x in (d/"timeline.jsonl").read_text().splitlines()]
    climb=next(x["sim_s"] for x in events if x["event"]=="stage" and x["phase"]=="CLIMB")
    with (d/"truth.csv").open() as f:
        truth=np.array([(float(x["sim_us"])*1e-6,float(x["z"])) for x in csv.DictReader(f)])
    t,z=truth.T
    ground=float(np.median(z[(t>=climb-1.5)&(t<climb)]))
    z=z-ground
    with (d/"feedback.jsonl").open() as f:
        data=[q for line in f if (q:=json.loads(line))["event"]=="bootstrap"
              and q["phase"] in ("CLIMB","SHIFT_RIGHT","EXCITE","SETTLE") and q["pressure_filtered"] is not None]
    sec=np.array([q["t"] for q in data])
    pressure=np.array([q["pressure_filtered"] for q in data])
    match=(sec>=t[0]+.7)&(sec<=t[-1])
    sec,pressure=sec[match],pressure[match]
    if not len(sec):
        raise ValueError("no overlapping pressure and truth samples")
    scan=[]
    for delay in np.arange(0,.705,.01):
        err=pressure-np.interp(sec-delay,t,z)
        scan.append(dict(lag_s=round(float(delay),2),rmse_m=float(np.sqrt(np.mean(err**2))),
                         median_error_m=float(np.median(err))))
    validated=(t>=climb)&(t<=sec[-1])
    return dict(scope="offline, Gazebo truth never returned to controller",
                samples=len(sec),climb_sim_s=climb,last_bootstrap_sim_s=float(sec[-1]),
                zero_truth_enu_m=ground,max_active_truth_height_m=float(np.max(z[validated])),
                max_active_filtered_height_m=float(np.max(pressure)),
                pressure_lag_fit=min(scan,key=lambda a:a["rmse_m"]),zero_shift=scan[0])


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("directory",type=Path)
    a=p.parse_args()
    with (a.directory/"pressure_dynamics.json").open("x") as f:
        json.dump(compare(a.directory),f,indent=2)
        f.write("\n")
