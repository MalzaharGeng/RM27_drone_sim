"""Independent timing and PX4 mode/fusion witness for the single optimized run."""
import json
import math
from pathlib import Path
import sys

from pyulog import ULog


d=Path(sys.argv[1])
rows=[json.loads(s) for s in (d/"timeline.jsonl").read_text().splitlines()]
stages={x["phase"]:x["sim_s"] for x in rows if x["event"]=="stage"}
events={x["event"]:x for x in rows if x["event"] in ("airborne_feedback","viba2","planned_landing_contact")}
audit=json.loads((d/"flight_audit.json").read_text())
m=audit["metrics"]
files=list(d.rglob("*.ulg"))
log=ULog(str(files[0]),["vehicle_control_mode","estimator_status_flags","vehicle_status"]) if len(files)==1 else None


def coherent(name, keys, begin, end, max_gap, expected=True):
    if log is None or begin is None or end is None or begin>=end:
        return False
    msg=log.get_dataset(name).data
    values=[(float(t)/1e6,all(msg[k][i]==expected for k in keys)) for i,t in enumerate(msg["timestamp"])]
    prev=[v for v in values if v[0]<=begin+.024]
    selected=prev[-1:]+[v for v in values if begin+.024<v[0]<=end+.012]
    t=[x[0] for x in selected]
    return bool(t and all(ok for _,ok in selected)
                and max(0.,begin-t[0],end-t[-1],*(b-a for a,b in zip(t,t[1:])))<=max_gap)


def span(a,b):
    return b-a if a is not None and b is not None else None


start=stages.get("PREFLIGHT")
viba=events.get("viba2",{}).get("sim_s")
contact=events.get("planned_landing_contact",{}).get("sim_s")
checks=dict(base_audit_pass=audit["verdict"]=="PASS",
            position_mode_to_planned_contact=coherent(
                "vehicle_control_mode",("flag_armed","flag_control_offboard_enabled",
                 "flag_control_position_enabled","flag_multicopter_position_control_enabled"),
                stages.get("HPAD_HOLD"),contact,.72),
            three_axis_visual_fusion_to_planned_contact=coherent(
                "estimator_status_flags",("cs_ev_pos","cs_ev_vel","cs_ev_hgt"),
                stages.get("HPAD_HOLD"),contact,1.45))
report=dict(verdict="PASS" if all(checks.values()) else "FAIL",stages_sim_s=stages,
            events=events,checks=checks,start_to_viba2_sim_s=span(start,viba),
            exercise_to_viba2_sim_s=span(stages.get("EXCITE"),viba),
            post_handoff_to_board_sim_s=span(stages.get("HPAD_HOLD"),stages.get("BOARD_HOVER")),
            first_failure=audit["controller"].get("first_failure"))
with (d/"diagonal_review.json").open("x") as f:
    json.dump(report,f,indent=2,allow_nan=False)
    f.write("\n")
print(json.dumps(report,ensure_ascii=False))
