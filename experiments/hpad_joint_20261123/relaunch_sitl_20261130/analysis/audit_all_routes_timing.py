"""Recompute the f04 combined-route timings from ULog, Gazebo truth, and Tag logs."""
import argparse
import csv
import json
from pathlib import Path
from statistics import median

from pyulog import ULog


def read_jsonl(path):
    with path.open() as stream:
        return [json.loads(line) for line in stream]


def lerp(a, b, x, y, v):
    return x + (y - x) * (v - a) / (b - a)


def position_control(directory, requested):
    logs = list((directory / "px4").rglob("*.ulg"))
    if len(logs) != 1:
        raise ValueError("expected exactly one PX4 ULog")
    log = ULog(str(logs[0]), ["vehicle_control_mode", "vehicle_status", "estimator_status_flags"])
    d = {item.name: item.data for item in log.data_list if item.multi_id == 0}
    control = d["vehicle_control_mode"]
    enabled = ("flag_armed", "flag_control_offboard_enabled", "flag_control_position_enabled",
               "flag_multicopter_position_control_enabled")
    timestamp = next(int(t) for i, t in enumerate(control["timestamp"])
                     if t >= round(requested * 1e6) and all(control[k][i] for k in enabled)
                     and not control["flag_control_termination_enabled"][i])
    status = d["vehicle_status"]
    n = next(i for i in range(len(status["timestamp"]) - 1, -1, -1)
             if status["timestamp"][i] <= timestamp)
    if status["nav_state"][n] != 14:
        raise ValueError("expected PX4 Offboard at position-control transition")
    flags = d["estimator_status_flags"]
    k = next(i for i in range(len(flags["timestamp"]) - 1, -1, -1)
             if flags["timestamp"][i] <= timestamp)
    if not all(flags[field][k] for field in ("cs_ev_pos", "cs_ev_hgt", "cs_ev_vel")):
        raise ValueError("external vision was not fused at position-control transition")
    return timestamp / 1e6


def audit(directory):
    timeline = read_jsonl(directory / "timeline.jsonl")

    def event(name, phase=None):
        return next(row for row in timeline if row["event"] == name
                    and (phase is None or row["phase"] == phase))

    def stage(phase):
        return event("stage", phase)["sim_s"]

    armed = [row["sim_s"] for row in timeline if row["event"] == "request" and row.get("action") == "ARM"]
    if len(armed) != 2:
        raise ValueError("expected two ARM requests in a completed round")
    with (directory / "truth.csv").open() as stream:
        truth = [(int(r["sim_us"]) / 1e6, {k: float(r[k]) for k in ("x", "y", "z", "vx", "vy")})
                 for r in csv.DictReader(stream) if r["name"] == "Drone-Harrier"]

    def sustained_crossing(axis, lower, upper, base, distance, sign, hold, speed=None):
        def enough(sample):
            return sign * (sample[axis] - base) >= distance and (
                speed is None or sign * sample["v" + axis] >= speed)
        for i, (t, row) in enumerate(truth):
            if not lower <= t < upper or not enough(row):
                continue
            j = i
            while j < len(truth) and truth[j][0] < t + hold:
                j += 1
            if j == len(truth) or not all(enough(y) for _, y in truth[i:j + 1]):
                continue
            t0, old = truth[i - 1]
            a, b = sign * (old[axis] - base), sign * (row[axis] - base)
            return (lerp(a, b, t0, t, distance) if a < distance <= b and
                    (speed is None or sign * old["v" + axis] >= speed) else t)
        raise ValueError(f"no confirmed {axis} motion after {lower}")

    def lift(arm_time, upper):
        ground = median(r["z"] for t, r in truth if arm_time - 1 <= t < arm_time)
        return sustained_crossing("z", arm_time, upper, ground, .005, 1, .25)

    def move(axis, lower, upper, sign):
        # Gazebo snapshots need not land exactly on the controller event.
        i = next(i for i, (t, _) in enumerate(truth) if t >= lower)
        t0, a = truth[i - 1]
        t1, b = truth[i]
        base = lerp(t0, t1, a[axis], b[axis], lower)
        return sustained_crossing(axis, lower, upper, base, .020, sign, .20, .030)

    with (directory / "orb_init_metrics.csv").open() as stream:
        solve = next(row for row in csv.DictReader(stream) if row["stage"] == "2" and row["completed"] == "1")
    s = {"start": event("start")["sim_s"], "hpad_liftoff": lift(armed[0], stage("SHIFT_RIGHT")),
         "viba2_trigger": float(solve["trigger_sensor_time"]),
         "viba2_observed": event("viba2")["sim_s"],
         "fusion_qualified": event("fusion_reference_qualified")["sim_s"],
         "px4_position_control": position_control(directory, stage("POSITION_REQUEST")),
         "outbound": stage("OUTBOUND"), "board_hover": stage("BOARD_HOVER"),
         "board_dwell_complete": event("hover_confirmed", "BOARD_HOVER")["sim_s"],
         "board_stopped": stage("BOARD_RELEASE"), "relaunch_stage": stage("RELAUNCH"),
         "board_liftoff": lift(armed[1], stage("TURN_HPAD")), "turn": stage("TURN_HPAD"),
         "return_route": stage("RETURN_ROUTE"), "front_tag_takeover": event("front_tag_takeover")["sim_s"],
         "tag_acquire": stage("TAG_ACQUIRE"), "tag_descent": stage("TAG_DESCEND"),
         "tag_flare": stage("TAG_FLARE"), "hpad_contact_confirmed": event("planned_hpad_contact")["sim_s"],
         "finished": event("continuous_finish")["sim_s"]}
    south_end = next(row["sim_s"] for row in timeline if row["event"] == "waypoint_reached"
                     and row.get("leg") == "south_turn")
    s["outbound_south_motion"] = move("y", s["outbound"], south_end, -1)
    s["forward_motion"] = move("x", south_end, s["board_hover"], 1)
    s["return_motion"] = move("x", s["return_route"], s["tag_acquire"], -1)
    s["front_tag_exposure"] = next(row["exposure_us"] / 1e6 for row in
                                  read_jsonl(directory / "return_front_tag.jsonl")
                                  if row["landmark"] == "hpad_rear_id1" and row["hamming"] == 0 and
                                  row["exposure_us"] >= round(s["return_route"] * 1e6))
    s["down_tag_exposure"] = next(row["exposure_us"] / 1e6 for row in
                                 read_jsonl(directory / "down_tag_quality.jsonl")
                                 if row["exposure_us"] >= round(s["tag_acquire"] * 1e6))
    if not s["viba2_observed"] <= s["fusion_qualified"] <= s["px4_position_control"]:
        raise ValueError("VIBA2 / fusion / position-control order unverified")

    def elapsed(start, stop):
        if s[stop] < s[start]:
            raise ValueError(f"inverted timing: {start}, {stop}")
        return round(s[stop] - s[start], 3)

    pairs = (("start", "hpad_liftoff"), ("hpad_liftoff", "px4_position_control"),
             ("px4_position_control", "outbound"), ("outbound", "board_hover"),
             ("outbound_south_motion", "board_hover"), ("forward_motion", "board_hover"),
             ("outbound", "board_dwell_complete"), ("board_hover", "board_dwell_complete"),
             ("board_dwell_complete", "board_stopped"), ("board_stopped", "board_liftoff"),
             ("board_liftoff", "turn"), ("relaunch_stage", "turn"), ("turn", "return_route"),
             ("turn", "front_tag_takeover"), ("return_route", "front_tag_exposure"),
             ("return_motion", "front_tag_exposure"), ("return_motion", "front_tag_takeover"),
             ("return_route", "tag_descent"), ("return_motion", "tag_descent"),
             ("tag_descent", "tag_flare"), ("tag_descent", "finished"), ("start", "finished"))
    return dict(run=directory.name, clock="Gazebo simulation seconds", events_sim_s=s,
                durations_sim_s={f"{a}_to_{b}": elapsed(a, b) for a, b in pairs},
                viba2_solve_wall_ms=float(solve["compute_ms"]))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("run", type=Path)
    args = cli.parse_args()
    print(json.dumps(audit(args.run), indent=2))
