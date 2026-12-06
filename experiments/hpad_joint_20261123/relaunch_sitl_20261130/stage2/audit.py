"""Independently score recorded fixture ULog, motor traffic, truth and historic Tag geometry."""
import argparse
import csv
import json
import math
from pathlib import Path
import statistics
import xml.etree.ElementTree as ET

import numpy as np
from pyulog import ULog

from prepare import CAND, EXP, ROOT, HISTORY, digest


def rates(d):
    return sorted(set(int(x) for x in d))


def finite_quat_tilt(q):
    n = math.hypot(*q)
    if not .98 <= n <= 1.02:
        raise ValueError("invalid recorded quaternion")
    _, x, y, _ = [x/n for x in q]
    return math.degrees(math.acos(np.clip(1-2*(x*x+y*y),-1.,1.)))


def selected(log):
    return {d.name:d.data for d in log.data_list if d.multi_id == 0}


def commands(source):
    if not source:
        return []
    keep = ("timestamp","command","source_system","source_component","target_system","target_component",
            "from_external","result","param1","param2")
    return [{k:(v.item() if hasattr(v,"item") else v) for k,v in zip(fields,row)
             if not isinstance(v,(float,np.floating)) or math.isfinite(v)}
            for fields in [[k for k in keep if k in source]]
            for row in zip(*(source[k] for k in fields),strict=True)]


def read_ulog(path):
    log = ULog(str(path))
    topics = selected(log)
    st = topics["vehicle_status"]
    act = topics["actuator_outputs"]
    flip = topics.get("flip_recovery_status",{})
    land = topics["vehicle_land_detected"]
    motors = np.array([act[f"output[{i}]"] for i in range(4)])
    parameters = {k:log.initial_parameters.get(k) for k in ("FLIP_EN","FLIP_ENTRY_ANG","FLIP_THR_HIGH",
                  "FLIP_THR_LOW","FLIP_OUT_DIRECT","EKF2_EV_CTRL","EKF2_EV_DELAY","EKF2_GPS_CTRL",
                  "COM_RC_IN_MODE","COM_OBL_RC_ACT","UXRCE_DDS_DOM_ID")}
    armed = st["arming_state"] == 2
    report = dict(path=str(path.resolve()), sha256=digest(path), dropouts=len(log.dropouts),
        coverage_s=[log.start_timestamp/1e6,log.last_timestamp/1e6], params=parameters,
        status_states=rates(st["nav_state"]), arming_states=rates(st["arming_state"]), armed=bool(armed.any()),
        commands=commands(topics.get("vehicle_command")), ack=commands(topics.get("vehicle_command_ack")),
        motor_frames=len(act["timestamp"]), motor_nonzero_frames=int((np.abs(motors)>.001).any(axis=0).sum()),
        last_landed=bool(land["landed"][-1]), last_contact=bool(land["ground_contact"][-1]),
        flip_status_count=len(flip.get("timestamp",[])), flip_result=rates(flip.get("result",[])),
        topic_frames={k:len(topics.get(k,{}).get("timestamp",[])) for k in
            ("vehicle_visual_odometry","offboard_control_mode","trajectory_setpoint","timesync_status",
             "input_rc","manual_control_input","manual_control_setpoint","estimator_status_flags")})
    if armed.any() and not armed[-1]:
        i = np.flatnonzero(armed)[-1]+1
        stop = st["timestamp"][i]
        report["disarm_s"] = float(stop/1e6)
        report["post_disarm_all_zero_frames"] = int((np.abs(motors[:,act["timestamp"]>=stop]) <= .001).all(axis=0).sum())
    return report


def fixture(path):
    log, = (path/"px4").rglob("*.ulg")
    r = read_ulog(log)
    with (path/"truth.csv").open() as f:
        rows = list(csv.DictReader(f))
    final = rows[-1]
    tail = [x for x in rows if int(final["sim_us"])-int(x["sim_us"]) <= 1_000_000]
    def enu(x):
        return [float(x[k]) for k in "xyz"]
    def tilt(x):
        return finite_quat_tilt([float(x[k]) for k in ("qw","qx","qy","qz")])
    ages = []
    p_windows = []
    fused = local_valid = None
    statuses = []
    with (path/"telemetry.jsonl").open() as f:
        for line in f:
            item=json.loads(line)
            ev=item["event"]
            if ev=="timesync_status" and "observed_offset" in item:
                ages.append(abs(item["observed_offset"]-item["estimated_offset"]))
            elif ev=="estimator_status_flags":
                fused = [item[k] for k in ("cs_ev_pos","cs_ev_vel","cs_ev_hgt")]
            elif ev=="local_position":
                local_valid = [item[k] for k in ("xy_valid","z_valid","v_xy_valid","v_z_valid")]
            elif ev=="pressure":
                p_windows.append(item["pressure_pa"])
            elif ev=="status":
                statuses.append(item["pre_flight_checks_pass"])
    flip_path=path/"flip_dds.jsonl"
    flip_msgs = [json.loads(x) for x in flip_path.read_text().splitlines()] if flip_path.is_file() else []
    # The disabled module reports NaN for tilt while idle; preserve it as
    # a missing value. Airframe attitude was measured independently.
    for msg in flip_msgs:
        if isinstance(msg.get("tilt_deg"),float) and not math.isfinite(msg["tilt_deg"]):
            msg["tilt_deg"] = None
    texture_path=path/"f04_opened.txt"
    texture_set = set(texture_path.read_text().splitlines())
    expected = {"model.sdf",*(f"meshes/{f.name}" for f in (CAND/"evidence/arena_texture_tuned_f04/rmuc_2027/meshes").glob("*.png"))}
    return dict(run=str(path), source=r, truth=dict(
            samples=len(rows),sim_coverage_s=[int(rows[0]["sim_us"])/1e6,int(final["sim_us"])/1e6],
            final_enu=enu(final),final_tilt_deg=tilt(final),
            final_one_second_position_span_m=max(math.dist(enu(x),enu(final)) for x in tail),
            final_one_second_tilt_range_deg=[min(map(tilt,tail)),max(map(tilt,tail))]),
        clock_notes="ULog and truth use simulator time; ROS source and receive are logged separately in host wall/monotonic time",
        assets_opened=len(texture_set),all_f04_assets_opened=texture_set==expected,
        last_fused_ev_position_velocity_height=fused,last_px4_valid_xy_z_vxy_vz=local_valid,
        px4_preflight_true_frames=sum(statuses),
        px4_time_sync_residual_median_ms=statistics.median(ages)/1e3 if ages else None,
        pressure_last_50_median_pa=statistics.median(p_windows[-50:]) if p_windows else None,
        flip_dds_status_frames=sum(m["event"]=="status" for m in flip_msgs),
        flip_dds_control_frames=sum(m["event"]=="control" for m in flip_msgs),
        flip_dds_drive_frames=sum(m.get("action")==1 for m in flip_msgs),
        flip_dds_last_status=next((m for m in reversed(flip_msgs) if m["event"]=="status"),None))


def tag_evidence():
    old=EXP/"auto_kf_dual_armor_tag_terminal_roundtrip_20261128_16100"
    model=ROOT/"rm27_sim/models/drone_harrier/model.sdf"
    camera=ET.parse(model).find(".//sensor[@name='ov9281_down']/camera")
    width,height=[int(camera.findtext("image/"+k)) for k in ("width","height")]
    f=(width/2)/math.tan(float(camera.findtext("horizontal_fov"))/2)
    # Limit for a centered, axis-aligned tag: with 20 px border it is
    # impossible to see all four corners any closer than this height.
    alt=.136*f/(min(width,height)-40)
    with (old/"tag_terminal.csv").open() as fd:
        rows=list(csv.DictReader(fd))
    report = json.loads((old/"armor_tag_terminal_audit.json").read_text())
    flare=next(r for r in rows if r["stage"]=="TAG_FLARE")
    return dict(scope="historic ALTCTL and optical geometry only; no stage-two terminal qualification",
                body_center_at_touchdown_z_enu_m=1.9558063, sensor_height_over_tag_at_contact_m=1.9558063-.0336-1.9203,
                optical_near_clip_m=float(camera.findtext("clip/near")),
                best_centered_full_tag_distance_with_border_m=alt,
                last_new_exposure_us=int(flare["exposure_us"]),
                historic_flare_body_above_tag_m=float(flare["height"]),
                historic_tag_flare_xy_measurement_m=math.hypot(float(flare["east"]),float(flare["north"])),
                historic_touchdown_horizontal_error_m=report["pad_xy_error_m"],
                historical_true_tag_rows=len(set(r["exposure_us"] for r in rows)),
                source_hashes={str(p):digest(p) for p in (model,old/"tag_terminal.csv",
                                                            old/"armor_tag_terminal_audit.json")})


def main():
    args=argparse.ArgumentParser()
    args.add_argument("output",type=Path)
    args.add_argument("fixtures",nargs="+",type=Path)
    a=args.parse_args()
    hist={}
    for name in ("direct_f04_stage1_20261202_07","direct_f04_stage1_20261202_03","direct_f04_stable_20261203_01"):
        d=CAND/"evidence"/name
        audit=json.loads((d/"flight_audit.json").read_text())
        hist[name]=dict(stages=audit["stages"],reported_final_enu=audit["metrics"]["final_truth_enu"],
                         reported_post_disarm_zero_frames=audit["metrics"]["post_disarm_zero_frames"],
                         ulog=read_ulog(d/audit["metrics"]["ulog"]))
    result=dict(historical_stage1=hist,fixtures=[fixture(p.resolve()) for p in a.fixtures],
                tag=tag_evidence(),formal_powered_rounds=0)
    with a.output.open("x") as out:
        json.dump(result,out,indent=2,allow_nan=False)
        out.write("\n")


if __name__=="__main__":
    main()
