"""Replay the front Tag gate on the recorded pre-withdrawal hover, without truth input."""
import argparse
from bisect import bisect_right
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from f04_outbound_route import Leg
from hpad_frame import HpadFrame
from stage2.continuous_tag_guide import FRONT_MAX_AGE_US, FrontGuide


def rows(path):
    with path.open() as handle:
        return [json.loads(line) for line in handle]


def replay(run):
    timeline = rows(run/"timeline.jsonl")
    start = next(e for e in timeline if e["event"]=="front_tag_wait_in_corridor")
    stop = next(e for e in timeline if e["event"]=="stage" and e.get("first_failure"))
    turn = next(e for e in timeline if e["event"]=="stage" and e["phase"]=="RETURN_ROUTE")
    reg = next(e for e in timeline if e["event"]=="hpad_position_frame_registered")
    frame = HpadFrame(reg["enu_pad"], reg["px4_pad_ned"], reg["yaw_delta"], tuple(reg["epoch"]))
    c,s = math.cos(frame.yaw_delta),math.sin(frame.yaw_delta)
    def velocity(ned):
        n,e,d = ned
        return (c*e-s*n,s*e+c*n,-d)

    correction = velocity(turn["correction_ned"])
    manifest = json.loads((ROOT/"stage2/front_handoff_geometry.json").read_text())
    radii = manifest["swept_radii_m"]
    envelope = Leg(tuple(manifest["start_enu"]),tuple(manifest["end_enu"]),radii[0]-.06,radii[2]-.06)
    front = rows(run/"return_front_tag.jsonl")
    feedback = rows(run/"feedback.jsonl")
    local = [e for e in feedback if e["event"]=="local_position"]
    vision = [e for e in feedback if e["event"]=="vision"]
    ltimes = [e["mono_s"] for e in local]
    vtimes = [e["mono_s"] for e in vision]
    ftimes = [e["rx_mono_us"]/1e6 for e in front]
    old = FrontGuide()
    new = FrontGuide()
    dt0 = start["sim_s"]
    checks = 0
    registered = None
    for tick in rows(run/"setpoints.jsonl"):
        t = tick["sim_s"]
        if t is None or not start["sim_s"]<=t<stop["sim_s"]:
            continue
        dt = t-dt0
        dt0 = t
        if not 0<dt<=.20:
            continue
        now = tick["mono_s"]
        p = local[bisect_right(ltimes,now)-1]
        ev = vision[bisect_right(vtimes,now)-1]
        tag = front[bisect_right(ftimes,now)-1]
        sim_us = round(t*1e6)
        if not (0<=sim_us-tag["exposure_us"]<=FRONT_MAX_AGE_US and
                0<=now-tag["rx_mono_us"]/1e6<=.26 and
                abs(math.remainder(frame.yaw_to_ned(tag["yaw"],epoch=frame.epoch)-p["heading"],math.tau))<=.12):
            tag=None
        estimate = tuple(x-d for x,d in zip(frame.to_enu(p["ned"],epoch=frame.epoch),correction,strict=True))
        speed = velocity(p["velocity"])
        age = max(0.,min(.35,(p["sample_us"]-ev["sample_us"])/1e6))
        predicted = tuple(x+age*v for x,v in zip(ev["ned"],ev["velocity"],strict=True))
        agrees = (0<=now-ev["mono_s"]<=.23 and math.dist(predicted,p["ned"])<=.24 and
                  math.dist(p["velocity"],ev["velocity"])<=.38)
        old.step(tag,sim_us=sim_us,local_enu=estimate,velocity_enu=speed,dt=dt)
        used = new.stationary(tag,sim_us=sim_us,local_enu=estimate,velocity_enu=speed,dt=dt,
                              agrees=agrees,envelope=envelope)
        checks += 1
        if used is not None:
            registered=dict(sim_s=t,exposure_us=used,seconds_since_hold_started=t-start["sim_s"],
                            window_frames=len(new.stationary_samples),offset_enu_m=new.offset,
                            residual_m=math.dist(new.offset,new.registered),tag_position_enu_m=tag["xyz"],
                            tag_cross_track_m=envelope.error(tag["xyz"])[0])
            break
    return dict(run=run.name,old_wait_started_s=start["sim_s"],old_withdrawal_s=stop["sim_s"],
                old_engaged=old.engaged,polls=checks,registration=registered)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("run",type=Path)
    result=replay(p.parse_args().run)
    print(json.dumps(result,indent=2))
    raise SystemExit(0 if result["registration"] and not result["old_engaged"] else 1)
