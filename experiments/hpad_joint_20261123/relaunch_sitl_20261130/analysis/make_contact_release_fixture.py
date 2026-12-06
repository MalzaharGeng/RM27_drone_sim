"""Generate an unpowered Gazebo contact fixture from a recorded stationary pose."""

import argparse
import csv
import math
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

CAND = Path(__file__).resolve().parents[1]
ROOT = CAND.parents[2]
sys.path.insert(0,str(CAND/"stage2"))
from continuous_tof_observe import use_body_contact_primitive


def generate(trace,sim_us,shape,out):
    with trace.open(newline="") as f:
        row=min(csv.DictReader(f),key=lambda r:abs(int(r["sim_us"])-sim_us))
    if abs(int(row["sim_us"])-sim_us)>35_000 or math.hypot(*(float(row[f"v{k}"]) for k in "xyz"))>.035:
        raise ValueError("use a stationary truth sample")
    x,y,z,w=(float(row[k]) for k in ("qx","qy","qz","qw"))
    rpy=(math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)),
         math.asin(max(-1.,min(1.,2*(w*y-z*x)))),
         math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))
    scene=ET.parse(CAND.parent/"hangar_front_tag/rm27_hangar_front_tag.sdf")
    world=scene.find("world")
    old,=(el for el in world.findall("include") if el.findtext("name")=="Drone-Harrier")
    world.remove(old)
    for el in world.findall("plugin"):
        if el.get("name","").endswith("::Sensors"):
            world.remove(el)
    ET.SubElement(world,"plugin",filename="gz-sim-apply-link-wrench-system",
                  name="gz::sim::systems::ApplyLinkWrench")
    model=ET.parse(ROOT/"rm27_sim/models/drone_harrier/model.sdf").find("model")
    model.set("name","Drone-Harrier")
    p=[float(row[k]) for k in "xyz"]
    p[2]+=.010
    pose=ET.Element("pose")
    pose.text=" ".join(map(str,(*p,*rpy)))
    model.insert(0,pose)
    for link in model.findall("link"):
        for element in (*link.findall("sensor"),*link.findall("visual")):
            link.remove(element)
    base=model.find("link[@name='base_link']")
    if shape=="primitive":
        use_body_contact_primitive(base,ROOT/"rm27_sim/models/gabel_airframe/meshes/gabel_collision.stl")
    world.append(model)
    with out.open("xb") as stream:
        scene.write(stream,encoding="utf-8",xml_declaration=True)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("truth_csv",type=Path)
    p.add_argument("sim_us",type=int)
    p.add_argument("shape",choices=("mesh","primitive"))
    p.add_argument("output",type=Path)
    a=p.parse_args()
    generate(a.truth_csv,a.sim_us,a.shape,a.output)


if __name__=="__main__":
    main()
