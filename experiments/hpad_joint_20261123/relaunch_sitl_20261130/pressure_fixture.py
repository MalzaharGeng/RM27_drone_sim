"""Unpowered Gazebo fixture: apply measured-height steps to the same sensor SDF."""
import argparse
import csv
import json
import math
from pathlib import Path
import statistics
import time
import xml.etree.ElementTree as ET

from gz.msgs.boolean_pb2 import Boolean
from gz.msgs.fluid_pressure_pb2 import FluidPressure
from gz.msgs.pose_pb2 import Pose
from gz.transport import Node

from pressure_height import pressure_height_m


def write_sdf(model, out):
    sensor = ET.parse(model).find(".//sensor[@type='air_pressure']")
    assert sensor.findtext("update_rate") == "50"
    doc=ET.fromstring("""<sdf version="1.9"><world name="pressure_fixture">
    <plugin name="gz::sim::systems::Physics" filename="gz-sim-physics-system"/>
    <plugin name="gz::sim::systems::UserCommands" filename="gz-sim-user-commands-system"/>
    <plugin name="gz::sim::systems::AirPressure" filename="gz-sim-air-pressure-system"/>
    <physics name="fixture" type="dart"><max_step_size>.004</max_step_size><real_time_factor>1</real_time_factor></physics>
    <model name="fixture"><pose>0 0 1.9558063 0 0 0</pose><static>true</static>
    <link name="base_link"/></model></world></sdf>""")
    doc.find(".//link").append(sensor)
    ET.ElementTree(doc).write(out)


def collect(directory):
    node=Node()
    z=1.9558063
    topic="/world/pressure_fixture/model/fixture/link/base_link/sensor/air_pressure_sensor/air_pressure"
    rows=[]
    assert node.subscribe(FluidPressure,topic,lambda p: rows.append(
        ((p.header.stamp.sec+p.header.stamp.nsec/1e9),time.monotonic(),p.pressure)))
    start=time.monotonic()
    while not rows and time.monotonic()-start<12:
        time.sleep(.05)
    assert rows
    steps=[(rows[0][0],z)]
    for amount in (.8, .52, 1.08, 0.):
        time.sleep(3.)
        req=Pose(name="fixture")
        req.position.z=z+amount
        req.orientation.w=1.
        before=rows[-1][0]
        ok,response=node.request("/world/pressure_fixture/set_pose",req,Pose,Boolean,2000)
        assert ok and response.data
        steps.append((before,z+amount))
    time.sleep(3.)
    raw=tuple(rows)
    baseline=statistics.mean(v for t,_,v in raw if t<steps[1][0]-.1 and t>steps[0][0]+.3)
    h=vprev=None
    angles=[]
    with (directory/"samples.csv").open("w") as f:
        w=csv.writer(f)
        w.writerow(("sim_s","host_mono_s","pressure_pa","pressure_height_m","filtered_m","filtered_velocity_m_s","fixture_command_height_m"))
        for t,mono,p in raw:
            desired=next(v for s,v in reversed(steps) if t>=s)-z
            value=pressure_height_m(p,baseline)
            if h is None:
                dt=0.
                h,v=0.,0.
            else:
                dt=t-vprev
            old=h
            if dt>0:
                h+=dt/(.28+dt)*(value-h)
                v+=dt/(.35+dt)*((h-old)/dt-v)
            vprev=t
            angles.append((t,desired,value,h,v))
            w.writerow((t,mono,p,value,h,v,round(desired,6)))
    summaries=[]
    for i,(t,sz) in enumerate(steps):
        end=steps[i+1][0] if i+1<len(steps) else raw[-1][0]
        steady=[(r,h,v) for s,_,r,h,v in angles if t+1.4<s<end-.05]
        m=statistics.mean(x[2] for x in steady)
        f=statistics.mean(x[1] for x in steady)
        true=sz-z
        delay=None
        if i:
            target=(steps[i-1][1]-z)*.37+true*.63
            direction=math.copysign(1.,sz-steps[i-1][1])
            delay=next((s-t for s,_,r,h,_ in angles if t<s<end and direction*(h-target)>=0),None)
        summaries.append(dict(height_m=true,steady_bias_m=f-true,raw_sd_m=statistics.stdev(x[0] for x in steady),
                              filtered_sd_m=statistics.stdev(x[1] for x in steady), delay63_s=delay))
    passed=(all(abs(v["steady_bias_m"])<=.15 and v["filtered_sd_m"]<=.095 for v in summaries)
            and all(v["delay63_s"] is not None and .04<=v["delay63_s"]<=.8 for v in summaries[1:]))
    (directory/"pressure_fixture.json").write_text(json.dumps(dict(passed=passed,baseline_pa=baseline,
                                                                  count=len(raw),steps=summaries),indent=2)+"\n")
    print(json.dumps(summaries),flush=True)
    return int(not passed)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory",type=Path)
    parser.add_argument("--model",type=Path)
    args=parser.parse_args()
    if args.model:
        write_sdf(args.model,args.directory/"pressure.sdf")
    else:
        raise SystemExit(collect(args.directory))
