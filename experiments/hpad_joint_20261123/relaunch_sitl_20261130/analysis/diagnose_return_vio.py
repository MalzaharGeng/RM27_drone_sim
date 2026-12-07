"""Join raw bridge publications and the live EV guard by source sample ID."""
import argparse
import bisect
from collections import Counter
import csv
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from stage2.continuous_vio_guard import Continuity, Sample


def csv_rows(directory, name):
    with (directory / name).open(newline="") as f:
        return list(csv.DictReader(f))


def json_rows(directory, name):
    with (directory / name).open() as f:
        return [json.loads(line) for line in f]


def vector(row, keys):
    return tuple(float(row[k]) for k in keys.split())


def delta(a, b):
    return tuple(y - x for x, y in zip(a, b, strict=True))


def sample(row):
    return Sample(int(row["sample_us"]), int(row["reset_counter"]),
                  vector(row, "px py pz"), vector(row, "vx vy vz"))


def compare(a, b):
    dt = (b.stamp - a.stamp) * 1e-6
    displacement = delta(a.position, b.position)
    expected = tuple(.5 * (u + v) * dt for u, v in zip(a.velocity, b.velocity))
    return dict(dt_s=dt, displacement_m=displacement,
                velocity_integral_m=expected, residual_m=math.dist(displacement, expected))


def interp_truth(stamp, stamps, truth):
    at = bisect.bisect_left(stamps, stamp)
    if at < len(stamps) and stamps[at] == stamp:
        return vector(truth[at], "x y z")
    if 0 < at < len(stamps) and stamps[at] - stamps[at - 1] <= 40_000:
        frac = (stamp - stamps[at - 1]) / (stamps[at] - stamps[at - 1])
        a, b = (vector(r, "x y z") for r in truth[at - 1:at + 1])
        return tuple(x + frac * (y - x) for x, y in zip(a, b))
    return None


def read_optional(directory, name):
    return csv_rows(directory, name) if (directory / name).is_file() else []


def ulog_ev(directory, pair):
    """Confirm received samples by the exact float32 position and velocity."""
    from pyulog import ULog
    import numpy as np

    files = list((directory / "px4").rglob("*.ulg"))
    if len(files) != 1:
        return dict(available=False, ulog_files=len(files))
    log = ULog(str(files[0]), ["vehicle_visual_odometry", "vehicle_local_position", "vehicle_imu"])
    datasets = {d.name: d.data for d in log.data_list if d.multi_id == 0}
    if "vehicle_visual_odometry" not in datasets:
        return dict(available=False, file=str(files[0]))
    odom = datasets["vehicle_visual_odometry"]
    matches = []
    for row in pair:
        val = sample(row)
        mask = np.logical_and.reduce([
            odom[f"{field}[{i}]"] == np.float32(v)
            for field, vec in (("position", val.position), ("velocity", val.velocity))
            for i, v in enumerate(vec)])
        matches.append(dict(sample_us=val.stamp, received_sim_us=odom["timestamp"][mask].tolist(),
                            px4_sample_sim_us=odom["timestamp_sample"][mask].tolist()))
    anchor = next((m["received_sim_us"][0] for m in matches if len(m["received_sim_us"]) == 1), None)
    window = {}
    if anchor is not None:
        for topic, ts_key in (("vehicle_imu", "timestamp_sample"), ("vehicle_local_position", "timestamp")):
            if topic not in datasets:
                continue
            data = datasets[topic]
            stamps = data[ts_key]
            near = stamps[(stamps >= anchor - 150_000) & (stamps <= anchor + 150_000)]
            window[topic] = dict(samples=int(len(near)), max_sample_gap_us=int(np.diff(near).max())
                                 if len(near) > 1 else None)
    return dict(available=True, file=str(files[0]), observations=matches,
                px4_cadence_around_prior_receipt=window)


def unguarded_steps(pub, raw_ids, begin_wall_us, end_sample_us):
    """Screen only short adjacent bridge intervals before relay activation."""
    ids = raw_ids[bisect.bisect_left(raw_ids, begin_wall_us):
                  bisect.bisect_left(raw_ids, end_sample_us)]
    policy = Continuity()
    results = []
    for a, b in zip(ids, ids[1:]):
        previous, current = sample(pub[a]), sample(pub[b])
        if previous.epoch == current.epoch and 0 < b-a <= 120_000:
            valid, res, limit = policy.compare(previous, current)
            if not valid:
                results.append(dict(previous_sample_us=a, sample_us=b, residual_m=res, limit_m=limit))
    return results


def audit(directory):
    pub = {int(r["sample_us"]): r for r in csv_rows(directory, "px4_telemetry_sim_transport.csv")
           if r["event"] == "publish"}
    raw_ids = sorted(pub)
    rows = json_rows(directory, "vio_continuity.jsonl")
    first = next((r for r in rows if r["reason"] == "position_velocity_discontinuity"), None)
    timeline = json_rows(directory, "timeline.jsonl")
    turn = next((r for r in timeline if r["event"] == "stage" and r["phase"] == "TURN_HPAD"), None)
    pre = (unguarded_steps(pub, raw_ids, turn["wall_us"], rows[0]["sample_us"] if rows else raw_ids[-1] + 1)
           if turn and raw_ids else [])
    result = dict(run=directory.name, first_discontinuity=first, guard_counts=dict(Counter(r["action"] for r in rows)),
                  raw_discontinuities_before_relay_active=pre)
    if first is None:
        if not pre:
            return result
        # When the run never reaches the relay, use the first source
        # discontinuity in the turn, keeping it distinct from a rejected EV.
        prior_id, bad_id = (pre[0][k] for k in ("previous_sample_us", "sample_us"))
    else:
        i = rows.index(first)
        if not i or rows[i - 1]["action"] != "PASS":
            raise ValueError("no confirmed live relay baseline before first discontinuity")
        prior_id, bad_id = (r["sample_us"] for r in rows[i - 1:i + 1])
        guard = Continuity()
        guard.unlocked(sample(pub[prior_id]))
        mismatches, precision_edges, unpaired = [], [], []
        count = Counter()
        for observed in rows[i:]:
            key = observed["sample_us"]
            if key not in pub:
                unpaired.append(key)
                continue
            decision = guard.step(sample(pub[key]), observed["mono_s"], active=True)
            count[decision.action] += 1
            if decision.action != observed["action"] or decision.reason != observed["reason"]:
                mismatches.append(dict(sample_us=key, replay=decision.action, original=observed["action"]))
            elif decision.residual_m is not None and observed["residual_m"] is not None:
                if abs(decision.residual_m - observed["residual_m"]) > 3e-6:
                    precision_edges.append(key)
        result["replay"] = dict(counts=dict(count), mismatches=mismatches, unpaired=unpaired,
                                residual_mismatch_samples=precision_edges)
    a, b = pub[prior_id], pub[bad_id]
    source = lambda r: Sample(int(r["sample_us"]), int(r["reset_counter"]),
                              vector(r, "src_px src_py src_pz"), vector(r, "src_vx src_vy src_vz"))
    result.update(preceding_sample_us=prior_id, analyzed_sample_us=bad_id,
                  intervening_bridge_publications=
                  bisect.bisect_left(raw_ids, bad_id) - bisect.bisect_right(raw_ids, prior_id),
                  bridge_source=compare(source(a), source(b)), bridge_output=compare(sample(a), sample(b)))
    result["return_events"] = [r for r in timeline if
                               (r["phase"] == "RETURN_ROUTE" and r["event"] in
                                ("stage", "return_position_hold", "return_position_resumed"))
                               or r.get("first_failure", {}).get("phase") == "RETURN_ROUTE"]
    feedback = json_rows(directory, "feedback.jsonl")
    result["controller_received_analyzed_sample"] = any(
        r["event"] == "vision" and r["sample_us"] == bad_id for r in feedback)
    health = [r["health"] for r in feedback if r["event"] == "vio"
              and abs(r["wall_us"] - int(b["system_us"])) <= 350_000]
    result["vio_identity_near_failure"] = sorted({(r["instance_id"], r["map_id"], r["reference_epoch"],
                                                   r["clock_epoch"], r["reset_counter"]) for r in health})
    # Gate snapshot decisions can be overwritten by later evaluations of
    # the same sequence. Use immutable Submit columns, not the decision bit;
    # the transport log independently establishes actual bridge publication.
    snapshots = {int(r["sample_us"]): r for r in read_optional(directory, "vio_gate_snapshot.csv")
                 if int(r["sample_us"]) > 0}
    result["ulog"] = ulog_ev(directory, (a, b))
    if prior_id not in snapshots or bad_id not in snapshots:
        result["exposure_alignment"] = "legacy run omitted the exact Gazebo sim/system sample mapping"
        return result
    old, new = snapshots[prior_id], snapshots[bad_id]
    sim = [int(r["src_sim_us"]) for r in (old, new)]
    if any(int(r["src_sim_us"]) + int(r["map_offset_us"]) != int(r["sample_us"]) for r in (old, new)):
        raise ValueError("inconsistent source clock mapping")
    truth = csv_rows(directory, "truth.csv")
    stamps = [int(r["sim_us"]) for r in truth]
    points = [interp_truth(t, stamps, truth) for t in sim]
    rx = read_optional(directory, "native_stereo_rx.csv")
    delivery = json_rows(directory, "stereo_delivery.jsonl")
    tracking = {int(r["frame"]): r for r in read_optional(directory, "vio_local_map.csv")}
    tracking_rows = [tracking.get(int(r["frame_id"])) for r in (old, new)]
    source_dt = (sim[1] - sim[0]) * 1e-6
    imu_world_delta = delta(source(a).position, source(b).position)
    imu_world_integral = tuple(.5 * (u + v) * source_dt for u, v in zip(source(a).velocity, source(b).velocity))
    result.update(exposure_sim_us=sim,
                  exposure_delta_s=source_dt,
                  source_residual_on_sim_clock_m=math.dist(imu_world_delta, imu_world_integral),
                  truth_displacement_m=delta(*points) if all(p is not None for p in points) else None,
                  raw_camera_displacement_m=delta(*(vector(r, "raw_px raw_py raw_pz") for r in (old, new))),
                  navigation_transform_translation_delta_m=delta(*(vector(r, "map_tx map_ty map_tz") for r in (old, new))),
                  navigation_transform_quaternions=[vector(r, "map_qw map_qx map_qy map_qz") for r in (old, new)],
                  frame_chain=[{k:r[k] for k in ("pair", "frame_id", "map_id", "initial_kf_id", "clock_epoch",
                                                 "ref_epoch", "imu_count", "gyro_span_s", "cross_transform")}
                               for r in (old, new)],
                  native_stereo=[r for r in rx if int(r["source_sim_us"]) in sim],
                  independent_stereo=[r for r in delivery if r["exposure_us"] in sim],
                  tracking=tracking_rows)
    return result


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("runs", type=Path, nargs="+")
    cli.add_argument("--verify-replay", action="store_true",
                     help="require a recorded anomaly and exact relay decision replay for each run")
    args = cli.parse_args()
    results = [audit(p) for p in args.runs]
    print(json.dumps(results, indent=2, allow_nan=False))
    if args.verify_replay and any(not r["first_discontinuity"] or any(r["replay"][k]
            for k in ("mismatches", "unpaired", "residual_mismatch_samples")) for r in results):
        raise SystemExit(1)
