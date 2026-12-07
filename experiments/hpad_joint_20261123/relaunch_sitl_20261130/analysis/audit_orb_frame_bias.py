"""Join the optional ORB optimization trace to immutable bridge source samples."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path


def read(path):
    if not path.is_file():
        return []
    with path.open() as f:
        return list(csv.DictReader(f))


def audit(directory):
    records = read(directory/"vio_frame_bias_trace.csv")
    gate = {(int(r["frame_id"]),int(r["src_sim_us"])):r
            for r in read(directory/"vio_gate_snapshot.csv") if int(r["sample_us"])>0}
    mode_path = directory/"frame_bias_mode.txt"
    mode = mode_path.read_text().strip() if mode_path.is_file() else None
    bad_interval, missing, duplicates, traced, malformed = [], [], [], [], []
    seen = set()
    for line,r in enumerate(records,start=2):
        try:
            if None in r or any(v is None for v in r.values()):
                raise ValueError("unexpected number of columns")
            frame, exposure, anchor = (int(r[k]) for k in ("frame_id", "exposure_sim_us", "anchor_sim_us"))
            motion, bias = float(r["motion_dt_s"]),float(r["bias_dt_s"])
        except (KeyError,TypeError,ValueError):
            malformed.append(line)
            continue
        key = (frame,exposure)
        if key in seen:
            duplicates.append(key)
        seen.add(key)
        if mode=="frame" and (motion != bias or not 0 < motion
                              or abs(motion-(exposure-anchor)*1e-6)>.005):
            bad_interval.append(key)
        g = gate.get(key)
        if not g:
            missing.append(key)
        else:
            traced.append(dict(first_frame=frame, exposure_us=exposure, sample_us=int(g["sample_us"]),
                               optimizer=r["anchor"], motion_dt_s=motion, bias_dt_s=bias))
    return dict(run=directory.name,mode=mode,trace_rows=len(records),joined=len(traced),
                branches=dict(Counter(r["anchor"] for r in records)),duplicates=duplicates,
                bad_interval=bad_interval,malformed_lines=malformed,no_bridge_snapshot=missing,first_join=traced[0] if traced else None)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("run",type=Path)
    p.add_argument("--require-trace",action="store_true",help="require actual previous-frame optimization samples")
    args = p.parse_args()
    result = audit(args.run)
    print(json.dumps(result,indent=2))
    if result["duplicates"] or result["bad_interval"] or result["malformed_lines"] or (args.require_trace and
            (not result["branches"].get("last_frame") or not result["joined"])):
        raise SystemExit(1)
