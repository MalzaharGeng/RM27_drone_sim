"""Read-only H-pad survey registration for a run's Atlas coordinate frame."""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
from pyulog import ULog

MAX_TIME_US = 25_000
MAX_ANCHOR_DISAGREEMENT_M = .12


def q_product(a, b):
    return np.r_[a[0]*b[0] - np.dot(a[1:], b[1:]),
                 a[0]*b[1:] + b[0]*a[1:] + np.cross(a[1:], b[1:])]


def inverse(q):
    return q*np.array([1, -1, -1, -1])


def rotated(q, v):
    return v+2*np.cross(q[1:], np.cross(q[1:], v)+q[0]*v)


def vector(row, prefix, axes):
    v = np.array([float(row[prefix+k]) for k in axes])
    if not np.all(np.isfinite(v)):
        raise ValueError(f"nonfinite {prefix}")
    if axes == "wxyz":
        if abs(np.linalg.norm(v)-1) > .01:
            raise ValueError(f"invalid rotation {prefix}")
        v /= np.linalg.norm(v)
    return v


def reference(directory):
    tag = json.loads((directory/"tag_pose.json").read_text())
    anchor = json.loads((directory/"outbound_route_anchor.json").read_text())
    if tag["frame"] != "hpad_survey_ENU" or tag["camera"] not in ("front", "down"):
        raise ValueError("missing checked H-pad survey frame")
    stamp = int(tag["exposure_us"])
    logs = list((directory/"px4/log").rglob("*.ulg"))
    if len(logs) != 1:
        raise ValueError("registration expects the single outbound source log")
    log = ULog(str(logs[0]), ["vehicle_local_position", "estimator_status_flags"])
    local = log.get_dataset("vehicle_local_position").data
    flags = log.get_dataset("estimator_status_flags").data
    i = int(np.argmin(abs(local["timestamp_sample"].astype("int64")-stamp)))
    j = int(np.searchsorted(flags["timestamp"], stamp, side="right"))-1
    local_delta = int(local["timestamp_sample"][i])-stamp
    if abs(local_delta) > MAX_TIME_US or not all(local[k][i] for k in ("xy_valid", "z_valid", "heading_good_for_control")):
        raise ValueError("no synchronized valid PX4 pose at H-pad survey exposure")
    if j < 0 or stamp-int(flags["timestamp"][j]) > 1_600_000 or not all(
            flags[f"cs_ev_{k}"][j] for k in ("pos", "vel", "hgt")):
        raise ValueError("vision was not fused at the survey exposure")
    if [int(local[k+"_reset_counter"][i]) for k in ("xy", "z", "heading")] != anchor["resets"]:
        raise ValueError("PX4 reference reset between anchor and tag")
    theta = math.remainder(float(local["heading"][i])-(math.pi/2-tag["yaw"]), math.tau)
    q_ned_pad = np.array([math.cos(theta/2), 0, 0, math.sin(theta/2)])
    offset_enu = np.array(tag["origin"])-np.array(tag["xyz"])
    offset_h = offset_enu[[1,0,2]]*np.array([1,1,-1])
    p_ned = np.array([local[k][i] for k in "xyz"])
    tag_pad = p_ned+rotated(q_ned_pad, offset_h)
    disagreement = math.dist(tag_pad[:2], anchor["pad_ne_m"])
    if not np.all(np.isfinite(tag_pad)) or disagreement > MAX_ANCHOR_DISAGREEMENT_M:
        raise ValueError(f"survey/tag anchor disagreement: {disagreement:.3f} m")
    # Existing surveyed horizontal estimate is a median of several matched
    # frames. Use the synchronized tag sample for the provisional vertical/yaw.
    pad_ned = np.r_[anchor["pad_ne_m"], tag_pad[2]]
    with (directory/"gate_snapshot.csv").open(newline="") as f:
        rows = [r for r in csv.DictReader(f) if r["have_reference"] == "1" and r["ba2"] == "1" and r["valid"] == "1"]
    row = min(rows, key=lambda r: abs(int(r["src_sim_us"])-stamp))
    source_delta = int(row["src_sim_us"])-stamp
    if abs(source_delta) > MAX_TIME_US:
        raise ValueError("no synchronized healthy source transform")
    q_ned_world = vector(row, "flight_q", "wxyz")
    p_ned_world = vector(row, "output_origin_", "xyz")-rotated(q_ned_world, vector(row, "origin_", "xyz"))
    q_world_map = vector(row, "map_q", "wxyz")
    p_world_map = vector(row, "map_t", "xyz")
    q_ned_map = q_product(q_ned_world, q_world_map)
    p_ned_map = p_ned_world+rotated(q_ned_world, p_world_map)
    q_map_ned = inverse(q_ned_map)
    return dict(status="PROVISIONAL_SURVEY_ONLY", navigation_authorized=False,
                survey_exposure_sim_us=stamp, px4_time_delta_us=local_delta, vio_time_delta_us=source_delta,
                survey_anchor_disagreement_m=disagreement, pad_ned_m=pad_ned.tolist(),
                pad_origin_in_map_m=rotated(q_map_ned, pad_ned-p_ned_map).tolist(),
                pad_to_map_quat_wxyz=q_product(q_map_ned, q_ned_pad).tolist(),
                **{k:int(row[k]) for k in ("map_id", "ref_epoch", "clock_epoch")})


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("directory", type=Path)
    d = ap.parse_args().directory
    try:
        result = reference(d)
    except (OSError, ValueError, IndexError, KeyError, TypeError) as exc:
        result = dict(status="UNVERIFIED", navigation_authorized=False, reason=str(exc))
    (d/"hpad_registration.json").write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")
    print(result["status"])
    return int(result["status"] == "UNVERIFIED")


if __name__ == "__main__":
    raise SystemExit(main())
