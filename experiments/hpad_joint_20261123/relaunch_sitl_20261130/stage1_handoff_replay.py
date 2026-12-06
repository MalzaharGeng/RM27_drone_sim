"""Pass the recorded f04 settle observation through the corrected adapter.

This invokes the real observation/serialization functions without a ROS node,
publisher, simulator or replacement health evidence.
"""
import csv
from dataclasses import asdict
from io import StringIO
import json
from pathlib import Path
import sys
from types import SimpleNamespace as NS

import numpy as np

from hpad_frame import HpadFrame
from sitl_f04_flight import Flight, VehicleOdometry


def nested(value):
    return tuple(nested(v) for v in value) if isinstance(value,list) else value


def replay(d):
    rows=lambda name:[json.loads(s) for s in (d/name).read_text().splitlines()]
    timeline=rows("timeline.jsonl")
    fail=next(r for r in timeline if r["event"]=="stage" and r["phase"]=="WITHDRAW")
    assert fail["first_failure"]["reason"]=="TypeError: Object of type bool is not JSON serializable"
    sim,now=fail["sim_s"],fail["mono_s"]
    available=[r for r in rows("feedback.jsonl") if r["mono_s"]<now]
    def last(event):
        return next(r for r in reversed(available) if r["event"]==event)
    def recent_feedback(kind):
        data=last(kind)
        return data, data["mono_s"]
    def clocked(name, max_age):
        r,rx=recent_feedback(name)
        assert 0<=now-rx<=max_age, (name,now-rx)
        return r
    v=clocked("vision",.23)
    h=clocked("vio",.58)
    fusion=clocked("estimator_status_flags",2.65)
    lp=clocked("local_position",.20)
    stereo=last("stereo")
    align=last("alignment")
    initial=last("bootstrap")
    ref=next(r for r in timeline if r["event"]=="flight_reference")
    lock=next(r for r in timeline if r["event"]=="hpad_position_frame_registered")
    frame=HpadFrame(lock["enu_pad"],lock["px4_pad_ned"],lock["yaw_delta"],nested(lock["epoch"]))
    vals=lp["valid"]
    pose=NS(**dict(zip(("x","y","z","vx","vy","vz"),(*lp["ned"],*lp["velocity"]))),
            **dict(zip(("xy_valid","z_valid","v_xy_valid","v_z_valid","heading_good_for_control"),vals)),
            **dict(zip(("xy_reset_counter","z_reset_counter","heading_reset_counter","vxy_reset_counter","vz_reset_counter"),
                       lp["epoch"])),heading=lp["heading"])
    mono_records=rows("stereo_delivery.jsonl")
    received=[r for r in mono_records if r["accepted"] and r["callback_mono_s"]<=now]
    stereo_rx=received[-1]
    assert stereo_rx["exposure_us"]==stereo["exposure_us"]
    cpp=list(csv.DictReader((d/"px4_telemetry_sim_transport.csv").open()))
    cpp_ev=next(r for r in cpp if r["event"]=="publish" and int(r["sample_us"])==v["sample_us"])
    assert int(cpp_ev["pose_frame"])==VehicleOdometry.POSE_FRAME_NED
    f=NS(**dict(zip(("cs_ev_pos","cs_ev_vel","cs_ev_hgt"),fusion["fusion"])))
    att_data=clocked("attitude",.20)
    att=NS(q=att_data["q"],quat_reset_counter=att_data["epoch"])
    ev=NS(pose_frame=int(cpp_ev["pose_frame"]),reset_counter=v["epoch"],
          timestamp_sample=v["sample_us"])
    last_land=next(r for r in reversed(timeline) if r["event"]=="land" and r["mono_s"]<now)
    last_status=next(r for r in reversed(timeline) if r["event"]=="status" and r["mono_s"]<now)
    p0=ref["pressure_zero_pa"]
    with (d/"raw_pressure.csv").open() as pressure_file:
        rows_pressure=list(csv.DictReader(pressure_file))
    pressure=[(int(r["exposure_us"]),float(r["pressure_pa"])) for r in rows_pressure if float(r["mono_s"])<now]
    clock_epoch,att_epoch,stereo_epoch,track_epoch,bad_order=nested(initial["epoch"])
    assert att.quat_reset_counter==att_epoch
    buf=StringIO()
    stage=NS(cruise3=True, fusion_ready=fusion["fusion"]==[True,True,True] and lp["source_us"]>=fusion["source_us"],
             phase="SETTLE",clock=(sim,now,clock_epoch),pos_epoch=None,
             feedback=buf, health=(h["health"],h["mono_s"]),hpad_frame=frame,
             mat_epoch=frame.epoch[1],origin_locked_at=lock["sim_s"],yaw=ref["yaw_px4"],
             px0=ref["px4_ned"],cfg=json.loads(Path(__file__).with_name("f04_acceptance.json").read_text()),
             boot=NS(filtered=initial["pressure_filtered"],velocity=initial["vertical_velocity"]),
             pressures=pressure,pressure_rx=now-.005,pressure_gap=False,
             stereo_source_epoch=stereo_epoch,cursor=stereo["exposure_us"],track_epoch=track_epoch,
             stereo_bad_order=bad_order,lease=NS(stage="OWNED"),first_position=None,motor=None,
             sim_receipt={"estimator_status_flags":fusion["sim_s"]},
             samples={"attitude":(att,att_data["mono_s"]),"local_position":(pose,lp["mono_s"])})
    stage.record=lambda f,event,**row:Flight.record(stage,f,event,**row)
    stage.emit=lambda *args,**kwargs: (_ for _ in ()).throw(AssertionError("unexpected state change"))
    stage.recent=lambda name,*_ : {"local_position":pose,"estimator_status_flags":f,"vision":ev}[name]
    stage.register_hpad_in_vision=lambda *args:None # use the locked frame from the recorded run
    stage.fc_state=lambda *args:None # no position target was published; position_active remains false
    stage.input_stereo=lambda *args: (stereo["ne"],initial["stereo_velocity_ne"],tuple(np.asarray(stereo["enu"])))
    stage.vertical_accel=lambda *args:initial["vertical_acceleration_m_s2"]
    stage.fusion=lambda *args:Flight.fusion(stage,*args)
    # Freeze host age comparisons at the recorded callback time. Gazebo truth
    # is absent; this is the actual controller-side evidence.
    from unittest.mock import patch
    land=NS(contact=last_land["contact"],landed=last_land["landed"],freefall=last_land["freefall"])
    with patch("sitl_f04_flight.stamp",return_value=fail["wall_us"]):
        obs=Flight.observations(stage,now,sim,att,land,NS(nav_state=last_status["nav"]))
    result=json.loads(buf.getvalue().splitlines()[-1])
    assert type(obs.aligned) is bool and result["aligned"] is obs.aligned
    assert result["ekf_healthy"] and result["mature"] and result["aligned"]
    assert not result["position_active"]
    return dict(sim_s=sim,pressure_zero_pa=p0,alignment_serialized=result["aligned"],
                ekf_healthy=result["ekf_healthy"],position_offboard_active=result["position_active"],
                recorded_stereo_exposure_s=stereo["exposure_us"]/1e6,
                recorded_stereo_age_s=sim-stereo["exposure_us"]/1e6,
                logged_alignment=align, corrected_observation=asdict(obs),
                scope="recorded settle observation; previous bootstrap estimate and velocity reused; no simulator, publisher or position handoff")


if __name__=="__main__":
    print(json.dumps(replay(Path(sys.argv[1])),indent=2))
