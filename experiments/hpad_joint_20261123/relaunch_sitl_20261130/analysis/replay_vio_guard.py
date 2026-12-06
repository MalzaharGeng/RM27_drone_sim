"""Replay the continuous EV isolation policy on the original delivered samples."""

import argparse
from collections import Counter
import json
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from stage2.continuous_vio_guard import Continuity, Sample


def replay(directory):
    with (directory/"timeline.jsonl").open() as f:
        return_start=next(e for e in map(json.loads,f) if e["event"]=="stage" and e["phase"]=="RETURN_ROUTE")
    counts=Counter()
    first={}
    guard=Continuity()
    with (directory/"feedback.jsonl").open() as f:
        for r in map(json.loads,f):
            if r["event"]!="vision":
                continue
            if r["phase"] in ("WITHDRAW","COMPLETE"):
                break
            active=r["mono_s"]>=return_start["mono_s"]
            sample=Sample(r["sample_us"],r["epoch"],tuple(r["ned"]),tuple(r["velocity"]))
            decision=guard.step(sample,r["mono_s"],active=active)
            if active:
                counts[decision.action]+=1
                first.setdefault(decision.action,dict(sim_s=r["sim_s"],sample_us=sample.stamp,
                    reason=decision.reason,residual_m=decision.residual_m,limit_m=decision.limit_m))
    return dict(run=directory.name,counts=dict(counts),first=first,
                scope="Recorded-input decisions only; no modified PX4 fusion or trajectory is simulated.")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("run",type=Path)
    print(json.dumps(replay(p.parse_args().run),indent=2,allow_nan=False))
