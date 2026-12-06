"""Replay measured nested poses against the recorded control cadence and explicit solve-delay scenarios."""
import argparse
from bisect import bisect_right
import csv
import json
import math
from pathlib import Path
import statistics
import sys
from collections import deque

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(BASE))
from stage2.acceptance import TagSample, TerminalGate
from stage2.continuous_nested_timing import fresh_nested_pose
from pressure_height import pressure_height_m


def replay(d,delay_us):
    def records(name):
        with (d/name).open() as f:
            return [json.loads(row) for row in f]
    events=records("timeline.jsonl")
    start=next(e["sim_s"] for e in events if e["event"]=="stage" and e["phase"]=="TAG_ACQUIRE")
    stop=next(e["sim_s"] for e in events if e["event"]=="stage" and e.get("first_failure"))
    zero=next(e["pressure_zero_pa"] for e in events if "pressure_zero_pa" in e)
    data=[x for x in records("down_tag_quality.jsonl") if start-.20<=x["exposure_us"]/1e6<=stop]
    ticks=[x for x in records("setpoints.jsonl") if x["phase"]=="TAG_ACQUIRE"]
    samples=records("feedback.jsonl")
    loc=[x for x in samples if x["event"]=="local_position"]
    pt=[x["mono_s"] for x in loc]
    reg=next(x for x in events if x["event"]=="hpad_position_frame_registered")
    px,enu,delta=reg["px4_pad_ned"],reg["enu_pad"],reg["yaw_delta"]
    c,s=math.cos(delta),math.sin(delta)
    with (d/"raw_pressure.csv").open() as f:
        pressure=[(int(x["exposure_us"]),float(x["mono_s"]),float(x["pressure_pa"])) for x in csv.DictReader(f)]
    prt=[r[0] for r in pressure]
    target=(13.116631,7.032968,1.9558063)
    made=[q["rx_mono_us"]+delay_us for q in data]

    def evaluate(nested):
        window=None
        pad=deque(maxlen=14)
        used=set()
        for tick in ticks:
            mono=tick["mono_s"]
            sim=round(tick["sim_s"]*1e6)
            now=round(mono*1e6)
            index=bisect_right(made,now)-1
            if index<0:
                continue
            q=data[index]
            stamp=q["exposure_us"]
            rx=q["rx_mono_us"]
            pub=made[index]
            pos=loc[bisect_right(pt,mono)-1]
            n,e,z=[a-b for a,b in zip(pos["ned"],px,strict=True)]
            field=(enu[0]+e*c-n*s,enu[1]+n*c+e*s,enu[2]-z)
            heading=math.remainder(math.pi/2-q["yaw"]+delta-pos["heading"],math.tau)
            fresh=(fresh_nested_pose(sim_us=sim,now_us=now,exposure_us=stamp,receipt_us=rx,published_us=pub)
                   if nested else 0<=sim-stamp<=200_000 and 0<=now-rx<=230_000)
            if not (fresh and q["velocity"] is not None and math.dist(q["xyz"],field)<=.26 and abs(heading)<=.12):
                if window and window.last is not None and sim-window.last>240_000:
                    window.update(None,now_us=sim,now_mono_s=mono,position_offboard=True)
                    pad.clear()
                continue
            used.add(stamp)
            key=(q["epoch"],tuple(q["origin"]))
            if window is None:
                window=TerminalGate(key)
            speed=q["velocity"]
            xy=math.dist(q["xyz"][:2],target[:2])
            tag=TagSample("down","tag36h11",0,stamp,(pub if nested else rx)/1e6,key,
                          q["hamming"],q["margin"],q["minimum_corner_border_px"],q["reprojection_px"],
                          xy,math.hypot(*speed[:2]),speed[2])
            eligible=window.update(tag,now_us=sim,now_mono_s=mono,position_offboard=True)
            if not pad or stamp>pad[-1][0]:
                if pad and stamp-pad[-1][0]>250_000:
                    pad.clear()
                first=bisect_right(prt,sim-420_001)
                last=bisect_right(prt,sim)
                p=[v for t,r,v in pressure[first:last] if r<=mono]
                if len(p)>=10 and math.hypot(*pos["velocity"])<.14:
                    observed=target[2]+pressure_height_m(statistics.median(p),zero)
                    pad.append((stamp,q["xyz"][2],observed))
                else:
                    pad.clear()
            if (eligible and xy<=.045 and len(pad)>=6 and pad[-1][0]-pad[0][0]>=450_000
                    and max(q[1] for q in pad)-min(q[1] for q in pad)<=.04
                    and abs(statistics.median(q[1]-q[2] for q in pad))<=.19):
                return dict(qualified_at_sim_s=tick["sim_s"],used_frames=len(used),stable_frames=window.count)
        return dict(qualified_at_sim_s=None,used_frames=len(used))
    return dict(assumed_solve_us=delay_us,old=evaluate(False),revised=evaluate(True))


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("run",type=Path)
    cli.add_argument("--delay-us",type=int,nargs="+",default=[180_000,215_000,250_000])
    a=cli.parse_args()
    print(json.dumps([replay(a.run,d) for d in a.delay_us],indent=2))
