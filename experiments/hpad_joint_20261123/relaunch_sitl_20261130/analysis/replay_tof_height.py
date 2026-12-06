"""Recheck recorded stationary ToF and the lab's blind-zone floor returns."""

import argparse
import csv
import json
from pathlib import Path
from statistics import median
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from stage2.continuous_tof_height import HeightAid, SITL_PAD_CONTACT_M, SurfaceAnchor, project


def rays(csv_path):
    with csv_path.open(newline="") as stream:
        for row in csv.DictReader(stream):
            stamp=int(row["sim_us"])
            # Bench and static Harrier cases use a level, fixed body; this
            # replay verifies the range policy, not dynamic PX4 time alignment.
            yield project(stamp=stamp,now_us=stamp,attitude_sim_us=stamp,
                          q=(1.,0.,0.,0.),ned=(0.,0.,0.),distance=float(row["range_m"]),
                          lower=float(row["min_m"]),upper=float(row["max_m"]))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stationary_run",type=Path)
    parser.add_argument("bench_run",type=Path)
    args=parser.parse_args()
    anchor=SurfaceAnchor()
    samples=[]
    for ray in rays(args.stationary_run/"tof_observations.csv"):
        anchor.collect(ray,visual_height=0.,expected_contact=SITL_PAD_CONTACT_M)
        if ray is not None:
            samples.append(ray.height_m-ray.offset_down)
    echoes=[ray for ray in rays(args.bench_run/"near.csv") if ray is not None]
    rejected=sum(HeightAid().update(dt=.04,anchor=SITL_PAD_CONTACT_M,ray=ray,
                                    height=0.,surface_ok=True)[:2]==(0.,"near_blind_or_out_of_range")
                 for ray in echoes)
    passed=anchor.value is not None and len(echoes)>=5 and rejected==len(echoes)
    print(json.dumps(dict(passed=passed,stationary_samples=len(samples),
                          median_range_m=median(samples) if samples else None,
                          locked_body_clearance_m=anchor.value,
                          plausible_wrong_surface_echoes=len(echoes),rejected_echoes=rejected),indent=2))
    return 0 if passed else 1


if __name__=="__main__":
    raise SystemExit(main())
