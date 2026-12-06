"""Replay ground-anchor geometry and sample dwell from logged SITL feedback."""

import argparse
from bisect import bisect_right
import csv
import json
import math
from pathlib import Path
import statistics
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from pressure_height import pressure_height_m
from stage2.continuous_ground_reference import BoardAnchor, compatible_reset, matches_anchor
from stage2.continuous_window import GroundWindow


def replay(d):
    def rows(name):
        return [json.loads(s) for s in (d/name).read_text().splitlines()]
    t=rows("timeline.jsonl")
    stop=next(e for e in t if e["event"]=="request" and e["phase"]=="LAND" and e["action"]=="DISARM")
    ground=next(e for e in t if e["event"]=="stage" and e["phase"]=="RECOVER_SAME_MAP")
    epoch=next(e["epoch"] for e in t if e["event"]=="hpad_position_frame_registered")
    key=lambda p,v:(tuple(p["epoch"]),tuple(epoch[1]),v["epoch"])
    f=rows("feedback.jsonl")
    p=[r for r in f if r["event"]=="local_position"]
    pt=[x["mono_s"] for x in p]
    v=[r for r in f if r["event"]=="vision"]
    vt=[x["mono_s"] for x in v]
    with (d/"raw_pressure.csv").open() as stream:
        pressure=[(int(x["exposure_us"])/1e6,float(x["mono_s"]),float(x["pressure_pa"])) for x in csv.DictReader(stream)]
    def pa(sim,mono):
        window=[x for x in pressure if 0<=sim-x[0]<=.42 and x[1]<=mono]
        return statistics.median(x[2] for x in window) if len(window)>=10 and sim-window[-1][0]<=.15 else None
    lp=p[bisect_right(pt,stop["mono_s"])-1]
    lv=v[bisect_right(vt,stop["mono_s"])-1]
    pressure0=pa(stop["sim_s"],stop["mono_s"])
    if pressure0 is None:
        raise ValueError("planned stop has no pressure window")
    anchor=BoardAnchor(tuple(lv["ned"]),lp["heading"],pressure0,key(lp,lv))
    ready=None
    first=None
    window=GroundWindow()
    for e in v:
        if e["phase"]!="RECOVER_SAME_MAP":
            continue
        q=p[bisect_right(pt,e["mono_s"])-1]
        press=pa(e["sim_s"],e["mono_s"])
        new=key(q,e)
        ok=(compatible_reset(anchor.epoch,new) and all(q["valid"]) and math.hypot(*e["velocity"])<=.08
            and math.hypot(*q["velocity"])<=.08 and matches_anchor(anchor,local=q["ned"],vision=e["ned"],
                heading=q["heading"],pressure_pa=press,pressure_difference_m=pressure_height_m(press,pressure0) if press else None))
        if ok and first is None:
            first=e["sim_s"]
        if window.update(e["sample_us"],valid=ok,contrary=not ok,boundary=ground["wall_us"]):
            ready=dict(sim_s=e["sim_s"],epoch=new,frames=len(window.samples),
                       span_s=(window.samples[-1]-window.samples[0])/1e6)
            break
    return dict(run=d.name,anchor_ned=anchor.position,first_matching=first,qualified=ready,
                scope="Ground geometry, pressure, speed, counters and fresh window only; does not simulate release, land or arming authority.")


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("run",type=Path)
    print(json.dumps(replay(cli.parse_args().run),indent=2,allow_nan=False))
