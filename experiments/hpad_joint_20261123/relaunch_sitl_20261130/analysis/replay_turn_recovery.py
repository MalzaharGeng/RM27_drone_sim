"""Check the first turn-recovery decision on an archived SITL flight."""

import argparse
from bisect import bisect_right
import json
import math
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from hpad_frame import rotate_en_to_ne
from stage2.continuous_turn_recovery import TurnObservation, TurnRecovery, TurnSpace


def read_rows(directory,name):
    with (directory/name).open() as f:
        return [json.loads(line) for line in f]


def replay(directory, *, clearance=None, after_sim=None):
    timeline = read_rows(directory,"timeline.jsonl")
    entry = next(e for e in timeline if e["event"]=="stage" and e["phase"]=="TURN_HPAD")
    yaw_delta = next(e["yaw_delta"] for e in timeline if e["event"]=="hpad_position_frame_registered")
    recorded_stop = next((e for e in timeline if e["event"]=="stage"
                          and e.get("first_failure",{}).get("phase")=="TURN_HPAD"),None)
    feedback = read_rows(directory,"feedback.jsonl")
    positions = [e for e in feedback if e["event"]=="local_position" and e["phase"]=="TURN_HPAD"]
    position_times = [e["mono_s"] for e in positions]
    camera = read_rows(directory,"turn_down_hold.jsonl")
    camera_times = [e["rx_mono_us"]/1e6 for e in camera]
    by_exposure = {q["exposure_us"]:q for q in camera}
    space = None
    if clearance is not None:
        cert = json.loads(clearance.read_text())
        origin = entry.get("turn_origin_enu")
        if origin is None:
            # Historical origin: propagate the same board-anchored local
            # frame to the hover point that started the turn.
            ground = next(e for e in timeline if e["event"]=="stage" and e["phase"]=="RETURN_ACQUIRE")
            hover_ned = next(e["hold_ned"] for e in feedback if e["event"]=="return_turn")
            dn,de,dd = (a-b for a,b in zip(hover_ned,ground["ground_ned"],strict=True))
            c,s = math.cos(yaw_delta),math.sin(yaw_delta)
            origin = tuple(x+y for x,y in zip(ground["enu"],(c*de-s*dn,s*de+c*dn,-dd),strict=True))
        space = TurnSpace(tuple(origin),yaw_delta,tuple(cert["center_low_enu"]),tuple(cert["center_high_enu"]))
    policy = TurnRecovery(space)
    first = last = None
    minimum_room = None
    paired = 0
    unmatched = 0
    for event in feedback:
        if event["event"]!="return_turn" or (after_sim is not None and event["sim_s"]<after_sim):
            continue
        mono = event["mono_s"]
        i = bisect_right(position_times,mono)-1
        if i<0 and "velocity_ned_m_s" not in event:
            continue
        velocity = event["velocity_ned_m_s"] if "velocity_ned_m_s" in event else positions[i]["velocity"]
        observation = None
        if event["down_valid"]:
            q = by_exposure.get(event.get("down_exposure_us"))
            if q is None:
                # Older rows omitted the exposure. Find the causally
                # available observation that agrees with both recorded
                # displacement components; transport can queue newer rows.
                lo, hi = bisect_right(camera_times,mono-.37), bisect_right(camera_times,mono)
                q = next((x for x in reversed(camera[lo:hi])
                          if 0<=event["sim_s"]-x["exposure_us"]/1e6<=.24
                          and math.isclose(math.hypot(*x["offset_enu_m"]),event["down_drift_m"],abs_tol=1e-5)
                          and math.isclose(x["height_change_m"],event["down_height_change_m"],abs_tol=1e-6)),
                         None)
            if q is not None:
                offset = rotate_en_to_ne(*q["offset_enu_m"],yaw_delta)
                observation = TurnObservation(q["exposure_us"],offset,q["height_change_m"])
                paired += 1
            else:
                unmatched += 1
        decision = policy.step(sim=event["sim_s"],actual=event["actual_ned"],heading=event["actual_yaw"],
                               velocity=velocity,observation=observation,angular_ok=event.get("angular_ok",False))
        last = dict(sim_s=event["sim_s"], exposure_us=observation.exposure_us if observation else None,
                    action=decision.action, reason=decision.reason, down_drift_m=event["down_drift_m"],
                    outward_speed_m_s=decision.outward_speed_m_s, camera_speed_m_s=decision.camera_speed_m_s,
                    target_ned=decision.target_ned,yaw=decision.yaw,braking_room_m=decision.braking_room_m,
                    velocity_feedforward_ned=decision.velocity_feedforward_ned)
        if decision.braking_room_m is not None:
            minimum_room = (decision.braking_room_m if minimum_room is None
                            else min(minimum_room,decision.braking_room_m))
        if first is None and (decision.entered or decision.action=="STOP"):
            first = last
            if space is None:
                break
        if decision.action=="STOP":
            break
    return dict(run=directory.name,turn_start_sim_s=entry["sim_s"],first_decision=first,last_decision=last,
                minimum_braking_room_m=minimum_room,archived_stop=recorded_stop,paired=paired,unmatched=unmatched,
                scope="Decision only with no counterfactual motion. Does not predict actual stopping or resume.")


if __name__ == "__main__":
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("run",type=Path)
    args.add_argument("--clearance",type=Path,help="replay within this fixed collision certificate")
    args.add_argument("--after-sim",type=float,help="begin replay at the specified simulator time")
    options = args.parse_args()
    print(json.dumps(replay(options.run,clearance=options.clearance,after_sim=options.after_sim),
                     indent=2,allow_nan=False))
