"""Independent ULog audit for the simulator-only Offboard authorization probe."""
import argparse
import json
from pathlib import Path

import numpy as np
from pyulog import ULog


def audit(directory):
    f, = (directory/"px4/log").glob("*/*.ulg")
    names = ("vehicle_status","vehicle_command","vehicle_command_ack","offboard_control_mode",
             "input_rc","manual_control_input","actuator_outputs")
    log = ULog(str(f), list(names))
    data = {d.name:d.data for d in log.data_list if d.multi_id==0}
    nav, cmd, ack, hb, outputs = (data[k] for k in
                                  ("vehicle_status","vehicle_command","vehicle_command_ack",
                                   "offboard_control_mode","actuator_outputs"))
    request = ((cmd["command"]==176)&(cmd["source_system"]==245)&(cmd["source_component"]==191))
    enter = cmd["timestamp"][request & (cmd["param2"]==6)]
    release = cmd["timestamp"][request & (cmd["param2"]==2)]
    mode = nav["nav_state"]==14
    accepted = ((ack["command"]==176)&(ack["target_system"]==245)&(ack["target_component"]==191)&(ack["result"]==0))
    peak = max(float(np.max(np.abs(outputs[f"output[{i}]"]))) for i in range(4))
    checks = {
        "manual_input_disabled": log.initial_parameters.get("COM_RC_IN_MODE")==4,
        "native_offboard_loss_action_land": log.initial_parameters.get("COM_OBL_RC_ACT")==4,
        "entered_and_released": len(enter)==1 and len(release)==1 and np.any(mode)
          and enter[0]<=nav["timestamp"][mode][0]<release[0]<=nav["timestamp"][-1]
          and not mode[-1] and np.count_nonzero(accepted)>=2,
        "remained_disarmed": bool(np.all(nav["arming_state"]==1) and np.all(cmd["command"]!=400)),
        "no_manual_samples_logged": not any(k in data for k in ("manual_control_input","input_rc")),
        "zero_gazebo_outputs": peak==0.0,
        "fresh_attitude_offboard_stream": len(hb["timestamp"])>12 and bool(np.all(hb["attitude"])),
    }
    return dict(verdict="PASS" if all(checks.values()) else "FAIL",
                scope="direct authorization and release, disarmed SITL only",
                checks={k:bool(v) for k,v in checks.items()}, ulog=str(f.relative_to(directory)),
                mode_transitions=np.unique(nav["nav_state"]).tolist(), max_motor_output=peak,
                offboard_messages=len(hb["timestamp"]))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("run",type=Path)
    d=p.parse_args().run
    a=audit(d)
    (d/"independent_audit.json").write_text(json.dumps(a,indent=2)+"\n")
    print(a["verdict"])
    return int(a["verdict"]!="PASS")


if __name__=="__main__":
    raise SystemExit(main())
