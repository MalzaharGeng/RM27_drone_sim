"""Measure lift and ORB maturity on one run's simulation clock, offline."""
import argparse
import csv
import json
import math
from pathlib import Path
import statistics


def summarize(d):
    with (d/"timeline.jsonl").open() as f:
        events=[json.loads(x) for x in f]
    def event(kind,phase=None):
        return next((x for x in events if x["event"]==kind and (phase is None or x["phase"]==phase)),{})
    start=event("stage","PREFLIGHT").get("sim_s")
    climb=event("stage","CLIMB").get("sim_s")
    shift=event("stage","SHIFT_RIGHT").get("sim_s")
    excite=event("stage","EXCITE").get("sim_s")
    mature=event("viba2").get("sim_s")
    takeoff=event("airborne_feedback").get("sim_s")
    failure=next((x["first_failure"] for x in events if "first_failure" in x),None)
    with (d/"truth.csv").open() as f:
        truth=list(csv.DictReader(f))
    def sim(row):
        return float(row["sim_us"])/1e6
    prior=[float(x["z"]) for x in truth if climb is not None and climb-.8<sim(x)<climb]
    lift=None
    floor=None
    if prior:
        floor=statistics.median(prior)
        lift=next((sim(a) for i,a in enumerate(truth[:-5])
                    if sim(a)>=climb and all(float(x["z"])>=floor+.05 for x in truth[i:i+6])),None)
    ref=event("flight_reference")
    def right_at(t):
        if t is None or not truth or not ref:
            return None
        row=min(truth,key=lambda x:abs(sim(x)-t))
        if abs(sim(row)-t)>.08:
            return None
        x,y=ref["tag_xy_enu"]
        yaw=ref["tag_yaw_enu"]
        return math.sin(yaw)*(float(row["x"])-x)-math.cos(yaw)*(float(row["y"])-y)
    stop=(mature if mature is not None else failure.get("sim_s") if failure else None)
    heights=[float(x["z"])-floor for x in truth
             if excite is not None and stop is not None and floor is not None and excite<=sim(x)<=stop]
    band=[x for x in heights if .20<=x<=.40]
    orb=d/"orb_init_metrics.csv"
    info=[]
    if orb.exists():
        with orb.open() as f:
            info=[x for x in csv.DictReader(f) if x["completed"]=="1" and x["stage"]=="2"]
    def span(a,b):
        return round(b-a,3) if a is not None and b is not None and b>=a else None
    return dict(start_sim_s=start,climb_sim_s=climb,truth_liftoff_5cm_sim_s=lift,
                qualified_airborne_sim_s=takeoff,shift_right_sim_s=shift,
                excite_start_sim_s=excite,viba2_received_sim_s=mature,
                start_to_viba2_s=span(start,mature),liftoff_to_viba2_s=span(lift,mature),
                excitation_to_viba2_s=span(excite,mature),elapsed_after_liftoff_to_excitation_s=span(lift,excite),
                truth_right_at_excitation_m=right_at(excite),
                excitation_height_truth_m=(dict(min=min(heights),median=statistics.median(heights),
                                                max=max(heights),fraction_within_20_to_40_cm=len(band)/len(heights))
                                           if heights else None),
                orb_viba2_completed=info,first_failure=failure)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("directory",type=Path)
    a=p.parse_args()
    r=summarize(a.directory)
    with (a.directory/"excitation_timing.json").open("x") as f:
        json.dump(r,f,indent=2)
        f.write("\n")
    print(json.dumps(r,indent=2))
