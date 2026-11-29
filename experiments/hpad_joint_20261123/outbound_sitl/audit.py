"""Evidence-only audit. Historic prefixes and full single-leg flights are distinct."""
import argparse
import csv
import json
import math
from pathlib import Path
import re

import numpy as np
from pyulog import ULog

from config import (AUDIT_HEIGHT_TOLERANCE_M, AUDIT_MAX_SPEED_M_S, AUDIT_RADIUS_M,
                    HERE, profile)

TOPICS = ("vehicle_status", "vehicle_land_detected", "estimator_status_flags")
FLAGS = ("cs_ev_pos", "cs_ev_vel", "cs_ev_hgt")
TIMESTAMP = re.compile(r"^\[INFO\] \[(\d+\.\d+)\]", re.M)


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def transitions(data, field, prior, after):
    value = data[field]
    idx = np.flatnonzero((value[:-1] == prior) & (value[1:] == after)) + 1
    return data["timestamp"][idx].astype(int).tolist()


def fusion(flags, start, end):
    t = flags["timestamp"].astype("int64")
    left = np.searchsorted(t, start, side="right") - 1
    right = np.searchsorted(t, end, side="right")
    if left < 0 or right <= left or end <= start:
        return False
    return (max(np.diff(t[left:right]).max(initial=0), end-t[right-1], start-t[left]) <= 1_600_000
            and all(np.all(flags[k][left:right]) for k in FLAGS))


def truth_rows(path):
    with path.open(newline="") as f:
        rows = {int(r["sim_us"]): r for r in csv.DictReader(f)}
    return sorted(rows.items())


def xyz(row):
    return tuple(float(row[k]) for k in ("x", "y", "z"))


def speed(row):
    return math.hypot(*(float(row[k]) for k in ("vx", "vy", "vz")))


def sample_window(poses, start, end):
    window = [(t, row) for t, row in poses if start <= t <= end]
    stamps = [start, *(t for t, _ in window), end]
    if not window or max(b-a for a,b in zip(stamps, stamps[1:])) > 100_000:
        raise ValueError(f"incomplete truth evidence for {start}–{end} µs")
    return [row for _,row in window]


def log_time(line):
    return float(TIMESTAMP.match(line).group(1))


def assess(directory, route, historical):
    checks = {}
    metrics = {}
    bt = (directory / "bt.log").read_text(encoding="utf-8")
    pilot = (directory / "pilot.log").read_text(encoding="utf-8")
    stages = re.findall(r"state -> ([A-Z_]+)", pilot)
    required = ("TAKEOFF", "EXCITE", "INIT_SETTLE", "NAVIGATE", "TAKEOVER", "LAND", "LANDED")
    ordered = iter(stages)
    checks["takeoff_and_initialization"] = ("takeoff confirmed:" in pilot and
                                           all(any(s == phase for s in ordered) for phase in required))
    checks["planned_takeover"] = ("TASK COMPLETED:" in bt and
                                  "Task revoked: pilot_takeover" in bt and
                                  "completion hold elapsed: pilot takeover" in pilot)
    done = re.search(r"^.*state -> DONE\s*$", pilot, re.M)
    checks["stopped_after_landing"] = historical or (
        bool(done) and not any(stage.startswith(("RETURN_", "TAG_")) for stage in stages)
        and stages.count("ARM") == 1)
    hold_start = re.search(r"^.*BT task completed\s*$", pilot, re.M)
    hold_end = re.search(r"^.*completion hold elapsed: pilot takeover\s*$", pilot, re.M)
    if hold_start and hold_end:
        hold = log_time(hold_end[0]) - log_time(hold_start[0])
        metrics["post_arrival_hold_wall_s"] = round(hold, 3)
        checks["post_arrival_hold"] = hold >= route["completion_hold_s"] - .12
    else:
        checks["post_arrival_hold"] = False
    supervisor = read_json(directory / "supervisor.json")
    cleanup = read_json(directory / "cleanup_verify.json")
    checks["supervised"] = (supervisor.get("rows_seen", 0) > 0 and supervisor.get("warned") is False
                            and supervisor.get("triggered") is False)
    checks["cleanup"] = cleanup.get("clean") is True and cleanup.get("alive_members") == []
    if not historical:
        stamp = (directory / "experimental_world.sha256").read_text().split()
        lock = (directory / "outbound_baseline.sha256").read_text().splitlines()
        checks["locked_world"] = bool(stamp and any(
            line.split() == [stamp[0], "experiments/hpad_joint_20261123/hangar_front_tag/rm27_hangar_front_tag.sdf"]
            for line in lock))

    logs = sorted((directory / "px4/log").rglob("*.ulg"))
    checks["single_flight_log"] = len(logs) >= 1 if historical else len(logs) == 1
    dwell = re.search(r"CHECKERBOARD_DWELL start_sim_s=(\d+\.\d+) end_sim_s=(\d+\.\d+)", bt)
    if not logs or not dwell:
        checks["flight_evidence"] = False
        return checks, metrics
    ulog, *_ = logs
    log = ULog(str(ulog), list(TOPICS))
    status, land, flags = [log.get_dataset(topic).data for topic in TOPICS]
    arm = transitions(status, "arming_state", 1, 2)
    lift = transitions(land, "landed", 1, 0)
    landings = transitions(land, "landed", 0, 1)
    disarm = transitions(status, "arming_state", 2, 1)
    starts = status["timestamp"][np.flatnonzero((status["nav_state"][:-1] != 14) &
                                                 (status["nav_state"][1:] == 14)) + 1].astype(int).tolist()
    exits = status["timestamp"][np.flatnonzero((status["nav_state"][:-1] == 14) &
                                                (status["nav_state"][1:] != 14)) + 1].astype(int).tolist()
    contacts = transitions(land, "ground_contact", 0, 1)
    checks["one_ordered_flight"] = (all(len(seq) == 1 for seq in (arm, disarm, starts, exits, contacts))
                                    and bool(lift and landings))
    if not checks["one_ordered_flight"]:
        return checks, metrics
    start, stop, touch, end = starts[0], exits[0], contacts[0], disarm[0]
    ds, de = [round(float(t)*1e6) for t in dwell.groups()]
    checks["one_ordered_flight"] = (arm[0] < lift[0] < start < ds < de <= stop < touch <= landings[0]
                                     <= landings[-1] < end and all(touch < t < end for t in lift[1:]))
    checks["no_px4_failsafe"] = not np.any(status["failsafe"][(status["timestamp"] >= arm[0]) &
                                                           (status["timestamp"] <= end)])
    checks["vision_fusion"] = fusion(flags, start, landings[-1])
    # PX4's stricter landed flag can flicker while ground_contact stays true.
    # Accept that only with continuous contact and an independent ground trace below.
    in_contact = (land["timestamp"] >= touch) & (land["timestamp"] <= end)
    checks["confirmed_ground"] = bool(np.any(in_contact) and np.all(land["ground_contact"][in_contact])
                                      and land["landed"][-1] and status["arming_state"][-1] == 1)
    metrics.update(ulog=ulog.name, offboard_sim_us=[start, stop], contact_sim_us=touch,
                   landed_confirmed_sim_us=landings[-1], landed_flag_rechecks=len(lift)-1, disarm_sim_us=end,
                   dwell_sim_s=round((de-ds)/1e6, 3),
                   height_reference=log.initial_parameters.get("EKF2_HGT_REF"),
                   barometer_enabled=log.initial_parameters.get("EKF2_BARO_CTRL"))
    poses = truth_rows(directory / "truth.csv")
    hover = route["hover_enu_m"]
    hold = sample_window(poses, ds, stop)
    distances = [math.dist(xyz(row)[:2], hover[:2]) for row in hold]
    heights = [abs(xyz(row)[2] - hover[2]) for row in hold]
    speeds = [speed(row) for row in hold]
    checks["truth_hover"] = ((de-ds)/1e6 >= route["dwell_sim_s"] - .008 and
                             all(math.isfinite(v) and v <= cap for values, cap in (
                                 (distances, AUDIT_RADIUS_M), (heights, AUDIT_HEIGHT_TOLERANCE_M),
                                 (speeds, AUDIT_MAX_SPEED_M_S)) for v in values))
    ground = sample_window(poses, landings[0], end)
    touchdown = ground[-1]
    pos = xyz(touchdown)
    xy_error = math.dist(pos[:2], hover[:2])
    min_z, max_z = route["landing_height_enu_m"]
    checks["truth_landing"] = (xy_error <= AUDIT_RADIUS_M and speed(touchdown) <= AUDIT_MAX_SPEED_M_S
                                and all(min_z <= xyz(row)[2] <= max_z for row in ground))
    metrics.update(hold_max_xy_error_m=round(max(distances), 4),
                   hold_max_speed_m_s=round(max(speeds), 4), touchdown_truth_enu_m=pos,
                   landing_xy_error_m=round(xy_error, 4))
    return checks, metrics


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("directory", type=Path)
    ap.add_argument("--historical-prefix", action="store_true",
                    help="only inspect the first sortie of a prior roundtrip; never a single-leg PASS")
    args = ap.parse_args()
    directory = args.directory
    source = HERE / "profile.json" if args.historical_prefix else directory / "outbound_profile.json"
    out = {"run": directory.name, "scope": "historical_prefix" if args.historical_prefix else "single_leg"}
    try:
        checks, metrics = assess(directory, profile(source)["route"], args.historical_prefix)
        out.update(checks=checks, metrics=metrics, verdict=("PREFIX_PASS" if args.historical_prefix else "PASS")
                   if checks and all(checks.values()) else "FAIL")
    except (OSError, ValueError, KeyError, IndexError, AttributeError) as exc:
        out.update(verdict="FAIL", evidence_error=str(exc))
    data = json.dumps(out, indent=2, allow_nan=False) + "\n"
    if not args.historical_prefix:
        (directory / "outbound_audit.json").write_text(data)
    print(data, end="")
    return int(out["verdict"] == "FAIL")


if __name__ == "__main__":
    raise SystemExit(main())
