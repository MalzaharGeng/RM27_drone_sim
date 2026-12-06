"""Build a copy of the f04 world with only the initial aircraft pose changed."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import re
import xml.etree.ElementTree as ET

STAGE2 = Path(__file__).resolve().parent
CAND = STAGE2.parent
EXP = CAND.parent
ROOT = EXP.parents[1]
HISTORY = CAND / "evidence/direct_f04_stage1_20261202_07"
WORLD = EXP / "hangar_front_tag/rm27_hangar_front_tag.sdf"


def digest(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def prepare(out, tilt):
    report = json.loads((HISTORY / "flight_audit.json").read_text())
    assert report["stages"]["retreat_land_stop"] == "PASS"
    assert report["metrics"]["post_disarm_zero_frames"] >= 187
    with (HISTORY / "truth.csv").open() as f:
        row = list(csv.DictReader(f))[-1]
    xyz = [float(row[k]) for k in "xyz"]
    assert xyz == report["metrics"]["final_truth_enu"]
    x,y,z,w = [float(row[k]) for k in ("qx","qy","qz","qw")]
    roll = math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y))
    pitch = math.asin(2*(w*y-z*x))
    yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
    # A side fixture needs vertical room to fall to the same patch of floor.
    pose = [*xyz[:2], xyz[2]+(.015 if tilt == 0 else .18),
            roll if tilt == 0 else math.radians(tilt), pitch if tilt == 0 else 0., yaw]
    source = WORLD.read_bytes()
    pattern = rb"(<name>Drone-Harrier</name>\s*<pose>)([^<]+)(</pose>)"
    fixture, n = re.subn(pattern, lambda m: m[1]+(" ".join(f"{p:.10f}" for p in pose)).encode()+m[3], source)
    assert n == 1
    assert re.sub(pattern, rb"\1\3", fixture) == re.sub(pattern, rb"\1\3", source)
    assert ET.fromstring(fixture).find("./world").get("name") == "rm27_world"
    (out / "fixture.sdf").write_bytes(fixture)
    ulog = (HISTORY / report["metrics"]["ulog"]).resolve()
    assert ulog.is_file() and ulog.is_relative_to(HISTORY)
    paths = [WORLD, out/"fixture.sdf", HISTORY/"flight_audit.json", HISTORY/"timeline.jsonl",
             HISTORY/"truth.csv", ulog]
    (out / "fixture.json").write_text(json.dumps(dict(
        scope="second-stage startup fixture; no flight continuity", history=str(HISTORY),
        requested_initial_roll_deg=tilt, recorded_enu=xyz, fixture_pose_enu_rpy=pose,
        world_pose_only=True, sha256={str(p):digest(p) for p in paths}), indent=2)+"\n")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("output", type=Path)
    p.add_argument("tilt", choices=(0,90), type=int)
    a = p.parse_args()
    prepare(a.output, a.tilt)
