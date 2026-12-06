"""Check the new height rule at a recorded terminal barometer withdrawal."""

import argparse
import csv
from dataclasses import asdict
import json
from pathlib import Path
import statistics
import sys

CAND = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(CAND))
from pressure_height import pressure_height_m
from stage2.continuous_flare_height import CheckoutSample, PadHeightAnchor, check_height


def replay(d):
    def rows(name):
        with (d/name).open() as f:
            return [json.loads(line) for line in f]
    timeline=rows("timeline.jsonl")
    checkout=next(e for e in timeline if e["event"]=="stage" and e["phase"]=="TAG_FLARE")
    stop=next(e for e in timeline if e["event"]=="stage"
              and e.get("first_failure",{}).get("reason")=="terminal_independent_height_out_of_range")
    descent=next(e for e in timeline if e["event"]=="stage" and e["phase"]=="TAG_DESCEND")
    tag_origin_z=descent["target_body_enu"][2]
    feedback=rows("feedback.jsonl")
    local=[e for e in feedback if e["event"]=="local_position"]
    poses=rows("down_tag_quality.jsonl")
    with (d/"raw_pressure.csv").open() as f:
        pressure=list(csv.DictReader(f))
    # Older logs do not contain the full set of checkout rows. Reconstruct
    # the anchor from the recorded last visual samples and nearest PX4 poses.
    before=[q for q in poses if q["exposure_us"]<=checkout["exposure_us"] and q["velocity"] is not None]
    samples=[]
    for q in before[-checkout["window"]:]:
        sim=q["exposure_us"]/1e6
        p=min((p for p in local if p["mono_s"]<=checkout["mono_s"]),key=lambda e:abs(e["sim_s"]-sim))
        samples.append(CheckoutSample(q["exposure_us"],q["xyz"][2]-tag_origin_z,
                       checkout["pressure_pa"],tuple(p["ned"][:2]),p["ned"][2]))
    recorded_pressure=statistics.median(float(q["pressure_pa"]) for q in pressure
                     if 0<=stop["sim_s"]-int(q["exposure_us"])/1e6<=.42
                     and float(q["mono_s"])<=stop["mono_s"])
    old=checkout["height_above_contact"]+pressure_height_m(recorded_pressure,checkout["pressure_pa"])
    reconstructed=PadHeightAnchor.from_checkout(samples)
    anchor=PadHeightAnchor(reconstructed.contact_down_m,checkout["pressure_pa"],checkout["height_above_contact"])
    p=next(p for p in reversed(local) if p["mono_s"]<=stop["mono_s"])
    v=next(e for e in reversed(feedback) if e["event"]=="vision" and e["mono_s"]<=stop["mono_s"])
    dt=(p["sample_us"]-v["sample_us"])/1e6
    ev=v["ned"][2]+dt*v["velocity"][2] if -.10<=dt<=.35 and stop["mono_s"]-v["mono_s"]<=.23 else None
    tag=next(q for q in reversed(poses) if q.get("published_mono_us",q["rx_mono_us"])/1e6<=stop["mono_s"])
    fresh=0<=stop["sim_s"]-tag["exposure_us"]/1e6<=.20 and tag["velocity"] is not None
    new=check_height(anchor,local_down_m=p["ned"][2],vision_down_m=ev,
                     tag_up_m=tag["xyz"][2]-tag_origin_z if fresh else None,pressure_pa=recorded_pressure)
    return dict(run=d.name,sim_s=stop["sim_s"],anchor="reconstructed from recorded frames",
                old_baro_m=old,old_pass=-.16<=old<=.32,new=asdict(new))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("run",type=Path)
    a=p.parse_args()
    print(json.dumps(replay(a.run),indent=2,allow_nan=False))
