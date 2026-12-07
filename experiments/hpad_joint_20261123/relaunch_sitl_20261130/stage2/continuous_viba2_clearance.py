"""Survey the H-pad yaw candidate with the existing yaw-independent aircraft envelope."""
import argparse
import json
import math
import numpy as np
import trimesh
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import check_f04_clearance as base
from f04_cruise3 import digest
from continuous_bootstrap_yaw import CENTER_Z_M, MIN_START_Z_M
from continuous_turn_clearance import AIRFRAME_M


def check(reference):
    source=json.loads(reference.read_text())
    if not source["geometry_checked"] or source["mesh_hits"] or tuple(source["airframe_padding_m"])!=AIRFRAME_M:
        raise ValueError("missing conservative all-yaw airframe envelope")
    for name,expected in source["assets_sha256"].items():
        if digest(Path(name))!=expected:
            raise ValueError("survey resource changed: "+name)
    cfg=Path(base.HERE/"f04_acceptance.json")
    k=json.loads(cfg.read_text())
    xy=k["bootstrap_body_center_xy_enu_m"]
    center_lo=(xy[0][0],xy[1][0],CENTER_Z_M[0])
    center_hi=(xy[0][1],xy[1][1],CENTER_Z_M[1])
    # The Harrier's visible propeller meshes are positioned in base_link.
    # The long rotor joint offsets apply forces and have no collision shape.
    # Bound the contact cylinder and actual propeller meshes for all yaw
    # angles and the same original maximum tilt. Do not use a tighter limit
    # for the collision primitive than the cylindrical CAD enclosure.
    body=base.MODEL.parent.parent/"gabel_airframe/meshes/gabel_collision.stl"
    prop=sorted(body.parent.glob("harrier_rm27/prop_*.stl"))
    if len(prop)!=4:
        raise ValueError("expected the four base-link propeller meshes")
    bounds=[]
    for asset in (body,*prop):
        xyz=trimesh.load_mesh(asset,process=False).vertices
        bounds.append((float(np.max(np.linalg.norm(xyz[:,:2],axis=1))),float(np.max(np.abs(xyz[:,2])))))
    tangent=math.sin(math.radians(k["max_bank_pitch_deg"]))
    padxy=math.ceil(1000*max(math.hypot(r,z) for r,z in bounds))/1000
    padz=math.ceil(1000*max(z+r*tangent for r,z in bounds))/1000
    padding=(padxy,padxy,padz)
    previous=base.BOXES
    try:
        base.BOXES={"hpad_yaw":([x-a for x,a in zip(center_lo,padding,strict=True)],
                                [x+a for x,a in zip(center_hi,padding,strict=True)])}
        surveyed=base.survey()
    finally:
        base.BOXES=previous
    if not surveyed["passed"]:
        raise ValueError("H-pad yaw sweep intersects: "+str(surveyed["intersections"]))
    return dict(center_low_enu=center_lo,center_high_enu=center_hi,padding_m=padding,
                min_start_z_m=MIN_START_Z_M,tilt_deg=k["max_bank_pitch_deg"],intersections=surveyed["intersections"],
                assets_sha256=(source["assets_sha256"] | surveyed["sha256"] | {str(cfg):digest(cfg),
                               str(reference):digest(reference),str(Path(base.__file__)):digest(Path(base.__file__))}))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("output",type=Path)
    a=p.parse_args()
    report=check(Path(__file__).resolve().with_name("continuous_turn_geometry.json"))
    with a.output.open("x") as f:
        f.write(json.dumps(report,indent=2,sort_keys=True)+"\n")
