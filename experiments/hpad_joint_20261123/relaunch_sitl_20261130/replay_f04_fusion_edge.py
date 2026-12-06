"""Replay DDS callback order around first fusion; never change a run log."""
import argparse
import json
from pathlib import Path

from f04_fusion_edge import FusionEdge


def replay(d):
    edge=FusionEdge()
    latest=None
    switches=[]
    flag=None
    ready=None
    state=None
    for r in map(json.loads,(d/"feedback.jsonl").read_text().splitlines()):
        if r["sim_s"] is None or r["event"] not in ("estimator_status_flags","local_position"):
            continue
        if r["event"]=="estimator_status_flags":
            flag=r
        else:
            latest=r
        if flag and latest:
            state=(latest["source_us"],latest["sample_us"],tuple(latest["ned"]),
                   latest["heading"],tuple(latest["epoch"]),all(latest["valid"]))
            ok,error=edge.step(flag["source_us"],all(flag["fusion"]),state)
            if ok!=ready or error:
                ready=ok
                switches.append(dict(sim_s=r["sim_s"],ready=ok,error=error,
                                     position_sim_s=latest["sim_s"],flag_sim_s=flag["sim_s"],
                                     position_source_us=latest["source_us"],flag_source_us=flag["source_us"],
                                     reset_counters=latest["epoch"]))
            if error or ok:
                break
    return dict(run=d.name,changes=switches,scope="first fusion only; not a replay of position Offboard or flight")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("runs",type=Path,nargs="+")
    print(json.dumps([replay(d) for d in p.parse_args().runs],indent=2))
