"""Replay down-Tag exposure pairing with the controller's recorded DDS receipts."""
import argparse
import csv
import json
from pathlib import Path
import sys

CAND = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(CAND), str(CAND.parent/"tag_bootstrap")]
from pose_geometry import rotation
from stage2.continuous_tag_timing import WAIT_US, match_attitude


def replay(run):
    with (run/"feedback.jsonl").open() as handle:
        attitudes = [(round(e["mono_s"]*1e6),(e["sample_us"],rotation(e["q"]),e["epoch"]))
                     for line in handle if (e:=json.loads(line))["event"]=="attitude"]
    with (run/"timeline.jsonl").open() as handle:
        events = [json.loads(line) for line in handle]
    pause = next(e for e in reversed(events) if e["event"]=="down_tag_descent_paused")
    stop = next(e for e in events if e["event"]=="stage" and e.get("first_failure"))
    epoch = next(e[1][2] for e in reversed(attitudes) if e[0]<=round(pause["mono_s"]*1e6))
    result = []
    with (run/"tag_localizer.csv").open() as handle:
        for row in csv.DictReader(handle):
            sim = int(row["exposure_us"])
            if (row["camera"]!="down" or row["decision"]!="no_exposure_attitude"
                    or not pause["last_exposure_us"]<sim<=round(stop["sim_s"]*1e6)):
                continue
            tx, rx = int(row["capture_wall_us"]),int(row["receipt_mono_us"])
            nearby = [(t,a) for t,a in attitudes if rx-500_000<=t<=rx+WAIT_US and a[1] is not None]
            for now in sorted({rx,rx+WAIT_US,*[t for t,_ in nearby if t>rx]}):
                match = match_attitude(tx,[a for t,a in nearby if t<=now],epoch=epoch,waited_us=now-rx)
                if match is not None:
                    result.append(dict(exposure_us=sim, old_delta_us=int(row["attitude_delta_us"]),
                        method=match.method, waited_us=now-rx, bracket_us=match.bracket_us))
                    break
    return result


if __name__=="__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("run",type=Path)
    result = replay(cli.parse_args().run)
    print(json.dumps(result,indent=2))
    raise SystemExit(0 if any(r["method"]=="interpolated" for r in result) else 1)
