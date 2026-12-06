"""Replay contact-wait eligibility on recorded feedback, without simulating PX4."""

import argparse
from bisect import bisect_left, bisect_right
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from stage2.continuous_contact_wait import AIRBORNE_FLARE_S, CONTACT_WAIT_S, ContactWait
from stage2.continuous_flare_height import HeightCheck


def rows(path):
    with path.open() as stream:
        return [json.loads(line) for line in stream]


def replay(directory):
    timeline = rows(directory / "timeline.jsonl")
    stages = [e for e in timeline if e["event"] == "stage"]
    index = next(i for i, e in enumerate(stages) if e["phase"] == "TAG_FLARE")
    start = stages[index]
    stop = next((e for e in stages[index + 1:] if e["phase"] != "PAD_CONTACT_WAIT"), None)
    feedback = rows(directory / "feedback.jsonl")
    local = [e for e in feedback if e["event"] == "local_position"]
    position_times = [e["mono_s"] for e in local]
    setpoints = [e for e in rows(directory / "setpoints.jsonl")
                 if e["event"] == "position" and e["phase"] in ("TAG_FLARE", "PAD_CONTACT_WAIT")]
    setpoint_times = [e["mono_s"] for e in setpoints]
    policy = ContactWait()
    locked_xy = None
    entry = None
    failure = None
    skipped = reconstructed = checked = 0

    for e in feedback:
        if e["event"] != "flare_height" or e["mono_s"] < start["mono_s"]:
            continue
        if stop and e["mono_s"] >= stop["mono_s"]:
            break
        sim = e["sim_s"]
        if reason := policy.deadline(sim, start["sim_s"]):
            failure = dict(sim_s=sim, reason=reason)
            break
        if e["reason"]:
            # The live controller checks height holds separately.
            policy.reset_entry()
            continue
        i = bisect_right(position_times, e["mono_s"]) - 1
        j = bisect_left(setpoint_times, e["mono_s"])
        goal = setpoints[j] if j < len(setpoints) and setpoints[j]["sim_s"] == sim else None
        if "local_sample_us" in e:
            sample_us = e["local_sample_us"]
            velocity = e["velocity"]
            centered = e["centered"]
            xy_error = e["xy_error_m"]
        elif i >= 0 and goal is not None:
            # Legacy logs did not record centering or current target inline.
            # Reconstruct from the most recent PX4 sample and the command
            # generated on this tick. Only descent with a visible Tag implies
            # centering here; without a Tag the original rule used the hold.
            p = local[i]
            sample_us = p["sample_us"]
            velocity = p["velocity"]
            centered = bool(goal["landing"] or e["tag_m"] is None)
            xy_error = math.dist(p["ned"][:2], goal["ned"][:2])
            reconstructed += 1
        else:
            policy.reset_entry()
            skipped += 1
            continue
        if locked_xy is not None and i >= 0:
            xy_error = math.dist(local[i]["ned"][:2], locked_xy)
        height = HeightCheck(**{key: e[key] for key in HeightCheck.__dataclass_fields__})
        decision = policy.update(sim, sample_us=sample_us, height=height,
                                 xy_error_m=xy_error, velocity=velocity, centered=centered)
        checked += 1
        if decision.enter:
            locked_xy = goal["ned"][:2] if goal is not None else None
            entry = dict(sim_s=sim, fused_m=height.fused_m, vision_m=height.vision_m,
                         tag_m=height.tag_m, xy_error_m=xy_error, velocity_ned_m_s=velocity)
        if decision.failure:
            failure = dict(sim_s=sim, reason=decision.failure)
            break

    airborne_deadline = start["sim_s"] + AIRBORNE_FLARE_S
    return dict(
        run=directory.name, flare_start_sim_s=start["sim_s"],
        airborne_deadline_sim_s=airborne_deadline,
        entry=entry, contact_deadline_sim_s=entry["sim_s"] + CONTACT_WAIT_S if entry else None,
        archived_exit=stop, failure_on_recorded_samples=failure,
        deadline_at_archived_exit=policy.deadline(stop["sim_s"], start["sim_s"]) if stop else None,
        checked=checked, reconstructed=reconstructed, skipped=skipped,
        scope="Eligibility only, using pre-exit feedback; does not predict contact or disarm.",
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    print(json.dumps(replay(args.run), indent=2, allow_nan=False))
