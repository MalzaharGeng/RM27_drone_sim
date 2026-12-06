"""Validate frozen inputs before starting any simulator process."""
import json
import os
from pathlib import Path
import sys

from f04_cruise3 import CruiseRoute, digest, matched_position_gains


def check(directory, operation):
    route = CruiseRoute.read(directory=directory,snapshot=True)
    base = directory.parent
    source = base/"direct_f04_candidate_05"
    pressure = base/"direct_f04_pressure_01/pressure_fixture.json"
    geometry = base/"direct_f04_geometry_01/clearance.json"
    old_dry = source/"flight_audit.json"
    if not (json.loads(pressure.read_text())["passed"] and json.loads(geometry.read_text())["passed"]
            and json.loads(old_dry.read_text())["verdict"]=="PASS"):
        raise ValueError("missing frozen pressure, geometry or no-power proof")
    extra = {}
    if operation=="stage1":
        name = os.environ.get("RM27_STAGE1_DRY")
        if not name or Path(name).name!=name or not name.startswith("direct_f04_stage1_dry"):
            raise ValueError("the matching new stop-check result is required")
        dry = base/name
        checks = json.loads((dry/"flight_audit.json").read_text())
        params = json.loads((dry/"px4_parameters.json").read_text())
        if (checks["verdict"]!="PASS" or not checks["checks"]["all_motors_zero"]
                or params["EKF2_EV_DELAY"]!=route.config["ekf2_ev_delay_ms"]
                or not matched_position_gains(params)
                or not route.site_clear(dry)
                or not (dry/"board_camera_ready").is_file()
                or any((dry/file).read_bytes()!=(directory/file).read_bytes() for file in
                       ("cruise3_route.sha256","stage1_scene.sha256","stage1_control.sha256","f04.sha256"))
                or (source/"vio_build.sha256").read_bytes()!=(dry/"vio_build.sha256").read_bytes()):
            raise ValueError("the new stop-check does not match the powered configuration")
        extra["matching_stop_check"] = {"run":str(dry),"audit_sha256":digest(dry/"flight_audit.json")}
    report = dict(profile=route.config["profile"],ekf2_ev_delay_ms=route.config["ekf2_ev_delay_ms"],
                  isolated_network=True,viewer=True,excitation="right_low",ros_domain=63,
                  sdf_model_count=len(route.config["static_model_names"])+1,
                  protected_action="unchanged PX4 Offboard loss handling",
                  tracking_control=route.config["tracking_control"],
                  proof_sha256={str(p):digest(p) for p in (pressure,geometry,old_dry,source/"vio_build.sha256")},
                  **extra)
    with (directory/"stage1_prelaunch.json").open("x") as f:
        f.write(json.dumps(report,indent=2)+"\n")


if __name__=="__main__":
    check(Path(sys.argv[1]),sys.argv[2])
