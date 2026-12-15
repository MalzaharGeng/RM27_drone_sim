"""Static check of the final candidate line segments and frozen inputs."""
from dataclasses import replace
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from f04_cruise3 import CruiseLeg, CruiseRoute
from survey_return import ARENA, WORLD, digest, sweeping_hits
from continuous_all_routes import outbound, inbound
from continuous_route40_speed import route40_speed

def check(ref):
    original=json.loads(ref.read_text())
    for f,sum_ in original["source_hashes"].items():
        if digest(Path(f))!=sum_:
            raise ValueError(f"changed frozen asset: {f}")
    legs=tuple(route40_speed(v,"outbound") for v in CruiseRoute.read().legs)
    revised,connector=outbound(legs)
    names=("leave_board","climb_corridor","west_cruise","south_corridor","pad_corner","pad_top")
    old=[]
    for name in names:
        a,b,w=original["segments_enu"][name]
        old.append(route40_speed(CruiseLeg(tuple(a),tuple(b),w[0]-.055,max(.06,w[2]-.055),
                                                  name,.35,.20,.26,0.,.13),"return"))
    ret=inbound(old)
    old.clear()
    new_out=(*revised[:3],connector,revised[3])
    new_in=ret[1:4]
    # Reuse original section inflation; approach into the corner/connector
    # uses the larger adjacent sweep. No turn/precision landing edits.
    sizes=[(.16,.16,.17),(.16,.16,.17)]+[(.22,.22,.20)]*6
    def route_record(r):
        return [list(r.start),list(r.end),r.limit,r.vertical_limit]
    segments={z.name:(np.array(z.start),np.array(z.end),np.array(radii))
              for z,radii in zip((*new_out,*new_in),sizes,strict=True)}
    meshes=[*sorted((ARENA/"meshes").glob("*.stl")), WORLD.parent/"meshes/arena_safety_net.obj"]
    hits=sweeping_hits(segments,meshes)
    if any(hits.values()):
        raise ValueError(f"candidate mesh hits: {hits}")
    # Verify the same terrain/traffic-height assumption over changed main
    # segments that are on the previous corridor or its short joins.
    terrain=Path(__file__).resolve().parents[1]/"evidence/direct_f04_diagonal_20261202/terrain.npz"
    with np.load(terrain) as maps:
        gx,gy,top=(maps[k] for k in ("x","y","height"))
        gaps={}
        for leg in (*new_out[-1:],*new_in):
            q=np.linspace(leg.start,leg.end,1+max(1,int(np.ceil(np.linalg.norm(np.array(leg.start)-leg.end)/.04))))
            ix=np.abs(gx[:,None]-q[:,0]).argmin(axis=0); iy=np.abs(gy[:,None]-q[:,1]).argmin(axis=0)
            radius=3
            if np.min(ix)<radius or np.min(iy)<radius or np.max(ix)+radius>=len(gx) or np.max(iy)+radius>=len(gy):
                raise ValueError("terrain grid coverage")
            h=np.maximum.reduce([top[ix+i,iy+j] for i in range(-radius,radius+1) for j in range(-radius,radius+1)])
            gaps[leg.name]=float(np.min(q[:,2]-h-.20-1.25))
        if min(gaps.values())<.25:
            raise ValueError(f"candidate terrain gaps: {gaps}")
    script=Path(__file__).resolve()
    return dict(scope="static meshes and original terrain assumptions; not dynamic qualification",
                cases={v.name:route_record(v) for v in (*new_out,*new_in)},
                terrain_min_gaps_m=gaps,mesh_hits=hits, reference_sha256=digest(ref),
                code_sha256={z.name:digest(z) for z in (script,script.with_name("continuous_all_routes.py"))},
                terrain_sha256=digest(terrain))

if __name__=="__main__":
    a=Path(sys.argv[1]).resolve()
    result=check(a)
    with Path(sys.argv[2]).open("x") as f:
        json.dump(result,f,indent=2,sort_keys=True)
        f.write("\n")
