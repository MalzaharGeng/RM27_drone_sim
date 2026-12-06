"""Certify a board-turn center volume against the actual f04 collision scene."""

import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import trimesh

from survey_return import ARENA, ROOT, WORLD, clip_triangles, digest


CENTER_HALF_M = (.45, .45, .27)
AIRFRAME_M = (.34, .34, .21)
AIRFRAME_TILT_DEG = 20.


def pose(element):
    p = element.find("pose")
    if p is not None and p.attrib:
        raise ValueError("unsupported collision pose frame")
    x,y,z,r,p,yaw = map(float,element.findtext("pose","0 0 0 0 0 0").split())
    m = trimesh.transformations.euler_matrix(r,p,yaw)
    m[:3,3] = (x,y,z)
    return m


def extends_box(lo,hi,lower,upper):
    return bool(np.all(hi>=lower) and np.all(lo<=upper))


def check(reference):
    frozen = json.loads(reference.read_text())
    trusted = frozen["source_hashes"]
    if any(digest(Path(name))!=expected for name,expected in trusted.items()):
        raise ValueError("the frozen return survey inputs changed")
    a,b,_ = frozen["segments_enu"]["board_turn_16"]
    if a!=b or frozen["mesh_hits"]["board_turn_16"]:
        raise ValueError("the base turn site is not qualified")
    center = np.asarray(a)
    low,high = center-CENTER_HALF_M,center+CENTER_HALF_M
    swept_low,swept_high = low-AIRFRAME_M,high+AIRFRAME_M
    xr = ROOT/"rm27_sim/models"
    model = xr/"drone_harrier/model.sdf"
    hashes = {}

    def load(path):
        sha = digest(path)
        if str(path) in trusted and sha!=trusted[str(path)]:
            raise ValueError(f"survey asset changed: {path}")
        hashes[str(path)] = sha
        return ET.parse(path)

    # Bound the simulated body and propellers conservatively even at
    # maximum allowed tilt. Include the Gazebo force-application arms.
    aircraft = load(model).find("./model")
    body = xr/"gabel_airframe/meshes/gabel_collision.stl"
    propellers = sorted(body.parent.glob("harrier_rm27/prop_*.stl"))
    if len(propellers)!=4:
        raise ValueError("expected four propeller models")
    def bounds(path):
        hashes[str(path)] = digest(path)
        xyz = trimesh.load_mesh(path,process=False).vertices
        return float(np.max(np.linalg.norm(xyz[:,:2],axis=1))),float(np.max(np.abs(xyz[:,2])))
    body_r,body_z = bounds(body)
    arms = [pose(link)[:3,3] for link in aircraft.findall("link") if link.get("name","").startswith("rotor_")]
    if len(arms)!=4:
        raise ValueError("expected four rotor arms")
    prop = [bounds(path) for path in propellers]
    rotor_r = max(math.hypot(*a[:2]) for a in arms)+max(r for r,_ in prop)
    rotor_z = max(abs(a[2]) for a in arms)+max(z for _,z in prop)
    radius,z = max(body_r,rotor_r),max(body_z,rotor_z)
    if math.hypot(radius,z)>min(AIRFRAME_M[:2]) or z+radius*math.sin(math.radians(AIRFRAME_TILT_DEG))>AIRFRAME_M[2]:
        raise ValueError("airframe sweep exceeds the static inflation")

    hits = []
    checked = []
    def model_collisions(m, base, asset_dir):
        if m.findall("./include") or m.findall("./model"):
            raise ValueError("unsupported nested collision model")
        for link in m.findall("./link"):
            for c in link.findall("./collision"):
                transform = base @ pose(link) @ pose(c)
                name = "/".join(str(x.get("name")) for x in (m,link,c))
                checked.append(name)
                geom = c.find("geometry")
                mesh,box,plane = (geom.find(k) for k in ("mesh","box","plane"))
                if mesh is not None:
                    uri = mesh.findtext("uri")
                    mesh_path = Path(uri.removeprefix("file://")) if uri.startswith("file://") else asset_dir/uri
                    if not mesh_path.is_file() or str(mesh_path) not in trusted:
                        raise ValueError(f"unknown collision mesh: {uri}")
                    hashes[str(mesh_path)] = digest(mesh_path)
                    triangles = trimesh.load_mesh(mesh_path,process=False).triangles
                    scale = np.array(mesh.findtext("scale","1 1 1").split(),float)
                    vertices = (triangles*scale) @ transform[:3,:3].T + transform[:3,3]
                    overlap = clip_triangles(vertices,swept_low,swept_high)>0
                elif box is not None:
                    extents = np.array(box.findtext("size").split(),float)/2
                    half = np.abs(transform[:3,:3]) @ extents
                    overlap = extends_box(swept_low,swept_high,transform[:3,3]-half,transform[:3,3]+half)
                elif plane is not None and np.allclose(
                        transform[:3,:3] @ np.array(plane.findtext("normal").split(),float),(0,0,1)):
                    overlap = swept_low[2]<=transform[2,3]
                else:
                    raise ValueError(f"unsupported collision geometry: {name}")
                if overlap:
                    hits.append(name)

    world = load(WORLD).find("./world")
    includes = {inc.findtext("uri"):inc for inc in world.findall("./include")}
    if len(includes)!=len(world.findall("./include")) or set(includes)!={"model://rmuc_2027","model://drone_harrier"}:
        raise ValueError("unexpected models in the fixed world")
    arena = load(ARENA/"model.sdf").find("./model")
    inc = includes["model://rmuc_2027"]
    model_collisions(arena,pose(inc)@pose(arena),ARENA)
    for m in world.findall("./model"):
        model_collisions(m,pose(m),WORLD.parent)
    if hits:
        raise ValueError(f"inflated board-turn volume overlaps: {hits}")
    return dict(reference_sha256=digest(reference), survey_sha256=digest(Path(__file__)),
                center_low_enu=low.tolist(),center_high_enu=high.tolist(),airframe_padding_m=AIRFRAME_M,
                max_tilt_deg=AIRFRAME_TILT_DEG,geometry_checked=checked,mesh_hits=hits,assets_sha256=hashes)


if __name__=="__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("reference",type=Path)
    cli.add_argument("output",type=Path)
    args = cli.parse_args()
    certificate = check(args.reference)
    with args.output.open("x") as f:
        json.dump(certificate,f,indent=2,sort_keys=True)
        f.write("\n")
