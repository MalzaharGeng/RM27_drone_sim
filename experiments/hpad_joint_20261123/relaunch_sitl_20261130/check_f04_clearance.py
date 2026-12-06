"""Offline collision survey. Gazebo state is never an input to flight control."""
from pathlib import Path
import hashlib
import json
import sys
import xml.etree.ElementTree as ET

import numpy as np
import trimesh

HERE=Path(__file__).resolve().parent
WORLD=HERE.parent/"hangar_front_tag"/"rm27_hangar_front_tag.sdf"
MODEL=HERE.parents[2]/"rm27_sim"/"models"/"drone_harrier"/"model.sdf"
ARENA=HERE/"evidence"/"arena_texture_tuned_f04"/"rmuc_2027"
# Surveyed ENU boxes around planned envelope, inflated for the propeller disk,
# an attitude bound and expected tracking error. Ground is excluded only at
# the measured takeoff/landing surfaces.
BOXES = {
    "hpad_lift": ([12.935,6.805,1.965],[13.285,7.170,3.50]),
    "hpad_exit_climb": ([12.935,6.805,2.42],[13.285,7.170,4.78]),
    "high_corridor": ([12.55,6.45,4.03],[19.73,7.80,4.78]),
    "descent_column": ([18.55,6.49,1.43],[19.73,7.82,4.78]),
    "board_corridor": ([18.56,6.49,1.41],[24.26,8.63,2.13]),
    "board_descent": ([23.14,7.50,.365],[24.26,8.63,2.13]),
}


def clip_triangles(triangles, lo, hi):
    subset=triangles[np.all(triangles.max(axis=1)>=lo,axis=1)
                     & np.all(triangles.min(axis=1)<=hi,axis=1)]
    hits=0
    for tri in subset:
        poly=list(tri)
        for axis in range(3):
            for bound,sign in ((lo[axis],1),(hi[axis],-1)):
                if not poly: break
                out=[]
                prev=poly[-1]
                for cur in poly:
                    positive=sign*(cur[axis]-bound)>=0
                    previous=sign*(prev[axis]-bound)>=0
                    if positive!=previous:
                        out.append(prev+(cur-prev)*((bound-prev[axis])/(cur[axis]-prev[axis])))
                    if positive: out.append(cur)
                    prev=cur
                poly=out
            if not poly: break
        hits+=bool(poly)
    return hits


def survey():
    world, arena, model=map(ET.parse,(WORLD,ARENA/"model.sdf",MODEL))
    meshes={}
    for tree, root in ((world,WORLD.parent),(arena,ARENA)):
        for col in tree.findall(".//collision"):
            mesh=col.find("geometry/mesh")
            box=col.find("geometry/box")
            assert col.find("pose") is None or box is not None
            if mesh is not None:
                uri=mesh.findtext("uri")
                path=Path(uri[7:]) if uri.startswith("file://") else root/uri
                scale=np.array(mesh.findtext("scale","1 1 1").split(),float)
                meshes[path]=trimesh.load_mesh(path,process=False).triangles*scale
            elif box is not None:
                loc=np.array(col.findtext("pose").split(),float)
                assert not loc[3:].any()
                mesh=trimesh.creation.box(extents=np.array(box.findtext("size").split(),float))
                meshes[("world",col.get("name"))]=mesh.triangles+loc[:3]
    mass=sum(float(x.text) for x in model.findall(".//inertial/mass"))
    motor=[float(x.text) for x in model.findall(".//motorConstant")]
    speed=[float(x.text) for x in model.findall(".//maxRotVelocity")]
    assert len(motor)==len(speed)==4 and max(motor)==min(motor) and max(speed)==min(speed)==1000
    gravity=abs(float(world.findtext(".//gravity").split()[2]))
    rpm=(mass*gravity/sum(motor))**.5
    hits={name:{str(path):n for path,v in meshes.items() if (n:=clip_triangles(v,np.array(lo),np.array(hi)))}
          for name,(lo,hi) in BOXES.items()}
    body=MODEL.parent.parent/"gabel_airframe"/"meshes"/"gabel_collision.stl"
    body_bounds=trimesh.load_mesh(body,process=False).bounds.tolist()
    paths=[WORLD,MODEL,body,ARENA/"model.sdf",*[p for p in meshes if isinstance(p,Path)]]
    return dict(mass_kg=mass, gravity=gravity,motor_constants=motor,hover_rad_s=rpm,
                hover_normalized=(rpm-150)/850, boxes=BOXES,intersections=hits,
                passed=not any(hits.values()), body_collision_bounds_m=body_bounds,
                notes=("H-pad swept box includes 0.075 m per horizontal axis for body collision, tilt and survey error. "
                       "Below 1.965 m at the H pad the tagged surveyed deck and settled ground contact apply. "
                       "Virtual Gazebo force joints are not propeller collision geometry. "
                       "Survey only qualifies this SDF, not real hardware."),
                sha256={str(p):hashlib.file_digest(p.open("rb"),"sha256").hexdigest() for p in paths})


if __name__=="__main__":
    report=survey()
    Path(sys.argv[1]).write_text(json.dumps(report,indent=2)+"\n")
    print(json.dumps(report["intersections"],indent=2))
