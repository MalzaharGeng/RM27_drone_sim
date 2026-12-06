"""Independent truth/ULog audit for one continuous f04 round."""
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np
from pyulog import ULog

from audit import read_ulog, selected

PAD=(13.116631,7.032968,1.9558063)

def read_events(d,name):
    p=d/name
    return [json.loads(line) for line in p.read_text().splitlines()] if p.is_file() else []

def tof_report(d):
    flag=d/"tof_height_aid.txt"
    if not flag.is_file() or flag.read_text().strip()!="1":
        return None
    feedback=read_events(d,"feedback.jsonl")
    def applied(name):
        return len({r["exposure_us"] for r in feedback if r.get("event")==name
                    and r.get("source")=="aided" and r.get("exposure_us")
                    and (abs(r.get("setpoint_delta_down_m") or 0.)>=.001
                         or r.get("changed_descent_mode") is True)})
    lift=applied("tof_relaunch")
    flare=applied("tof_terminal_command")
    return dict(relaunch_applied_frames=lift,hpad_applied_frames=flare,
                verified_both_stages=lift>=3 and flare>=3)


def audit(d):
    event=read_events(d,"timeline.jsonl")
    phases={e["phase"]:e for e in event if e["event"]=="stage"}
    control=next((e for e in event if e["event"]=="continuous_finish"),{})
    why=next((e.get("first_failure") for e in event if e["phase"] in ("WITHDRAW","HUMAN_STOP")
              and e["event"]=="stage"),None)
    raw=d/"truth.csv"
    truth=list(csv.DictReader(raw.open())) if raw.is_file() else []
    def point(r):
        return tuple(float(r[k]) for k in "xyz")
    def at(sim):
        if sim is None or not truth:
            return None
        item=min(truth,key=lambda r:abs(int(r["sim_us"])/1e6-sim))
        return point(item) if abs(int(item["sim_us"])/1e6-sim)<=.10 else None
    pxs=list((d/"px4").rglob("*.ulg"))
    u=read_ulog(pxs[0]) if len(pxs)==1 else {}
    disarms=[]
    motor_windows=[]
    if u:
        obs=selected(ULog(str(pxs[0])))
        st=obs["vehicle_status"]
        act=obs["actuator_outputs"]
        it=np.flatnonzero((st["arming_state"][:-1]==2)&(st["arming_state"][1:]!=2))+1
        starts=np.flatnonzero((st["arming_state"][:-1]!=2)&(st["arming_state"][1:]==2))+1
        times=st["timestamp"]
        motor=np.array([act[f"output[{i}]"] for i in range(4)])
        mt=act["timestamp"]
        for i in it:
            nxt=next((times[j] for j in starts if j>i), None)
            sel=(mt>=times[i]) & ((mt<nxt) if nxt is not None else True)
            frame=motor[:,sel]
            disarms.append(float(times[i])/1e6)
            motor_windows.append(dict(frames=int(frame.shape[1]),four_zero=int((np.abs(frame)<=.001).all(axis=0).sum())))
    final=point(truth[-1]) if truth else None
    err=math.dist(final[:2],PAD[:2]) if final else None
    true_board=at(phases.get("BOARD_RELEASE",{}).get("sim_s"))
    true_lift=at(phases.get("TURN_HPAD",{}).get("sim_s"))
    true_tag=at(phases.get("TAG_FLARE",{}).get("sim_s"))
    command=[e for e in event if e["event"] in ("request","ack")]
    staged=next((e for e in event if e["event"]=="single_tag_baseline"),None)
    standalone=staged is not None
    recorded_profile=d/"continuous_profile.txt"
    profile=staged.get("profile","single_tag") if standalone else "continuous"
    if recorded_profile.is_file() and recorded_profile.read_text().strip()=="full_nested_tag":
        profile="full_nested_tag"
    expected_disarms=1 if standalone else 2
    terminal_ok=(len(disarms)==expected_disarms and motor_windows[-1]["four_zero"]>=100
                 and u.get("last_landed") and u.get("last_contact") and not u.get("dropouts")
                 and final is not None and abs(final[2]-PAD[2])<=.022 and err<=.08)
    passed = bool(terminal_ok and any(e["event"]=="planned_hpad_contact" for e in event)
                  and "hpad_normal_disarm_zero" in control.get("completed",[])
                  and sum(e["event"]=="start" for e in event)==1)
    if standalone or profile=="full_nested_tag":
        requested=next((e for e in command if e["event"]=="request" and e.get("action")=="DISARM"
                        and e["phase"] in ("TAG_FLARE","PAD_CONTACT_WAIT")
                        and e.get("param1")==0. and e.get("param2")==0.),None)
        normal_ack=bool(requested and any(e["event"]=="ack" and e.get("action")=="DISARM"
                        and e.get("result")==0 and e.get("component")==requested.get("component")
                        and e["sim_s"]>=requested["sim_s"] for e in command))
        passed=bool(passed and normal_ack)
    if standalone:
        passed=bool(passed and phases.get("TAG_DESCEND",{}).get("id")==0
                    and "single_tag_staging_reached" in control.get("completed",[])
                    and not {"OUTBOUND","BOARD_RELEASE","RETURN_ROUTE"}.intersection(phases))
    if profile=="full_nested_tag":
        required=(
            "board_landed_disarmed_zero", "old_offboard_released", "same_map_new_ground_pose",
            "fresh_position_offboard_and_arm", "vertical_relaunch_and_hover", "airborne_turn",
            "front_tag_return_guided", "hpad_approach_reached", "down_tag_centered",
        )
        order=("OUTBOUND","BOARD_RELEASE","RECOVER_SAME_MAP","RELAUNCH","TURN_HPAD",
               "RETURN_ROUTE","TAG_ACQUIRE","TAG_DESCEND","PAD_DISARM","COMPLETE")
        times=[phases.get(p,{}).get("sim_s") for p in order]
        # Accept only the complete sequence with a stopped board interval.
        passed=bool(passed and not standalone and why is None and all(t is not None for t in times)
                    and all(a<b for a,b in zip(times,times[1:]))
                    and set(required).issubset(control.get("completed",[]))
                    and motor_windows[0]["four_zero"]>0)
    return dict(verdict="PASS" if passed else "NOT_PASSED",run=str(d),first_failure=why,
                profile=profile,tof_height_aid=tof_report(d),
                viewer=(d/"viewer_window.txt").is_file(), start_count=sum(e["event"]=="start" for e in event),
                phases=phases,controller_completion=control.get("completed",[]),commands=command,
                board_truth_enu=true_board,relaunch_truth_enu=true_lift,tag_flare_truth_enu=true_tag,
                final_truth_enu=final,pad_error_m=err if "TAG_ACQUIRE" in phases else None,
                disarm_times_sim_s=disarms,motors_after_each_disarm=motor_windows,
                ulog=u,
                truth_coverage_s=[int(truth[0]["sim_us"])/1e6,int(truth[-1]["sim_us"])/1e6] if truth else [],
                ground_checks=[e for e in event if e["event"]=="same_map_ground_check"])

if __name__=="__main__":
    d=Path(sys.argv[1]).resolve()
    with (d/"continuous_audit.json").open("x") as out:
        json.dump(audit(d),out,indent=2,allow_nan=False)
        out.write("\n")
