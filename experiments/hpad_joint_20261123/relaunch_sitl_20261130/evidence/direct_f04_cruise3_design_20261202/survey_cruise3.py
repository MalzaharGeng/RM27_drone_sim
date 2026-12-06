"""Offline geometry check for a 3 m cruise option; not a controller input."""
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np
import trimesh

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
sys.path.insert(0,str(ROOT))
from check_f04_clearance import ARENA, WORLD

old=HERE.parent/"direct_f04_diagonal_20261202"
prior=json.loads((old/"route.json").read_text())
f=np.load(old/"terrain.npz")
gx,gy,ground=(f[k] for k in ("x","y","height"))
plate=np.array(prior["plate_center_enu"])
hover=np.array(prior["hover_enu"])
back=np.array(prior["landing_hover_enu"])
touch=np.r_[back[:2],prior["landing_body_z_m"]]
anchor=np.array(prior["start_center_enu"])
cruise=np.r_[anchor[:2],3.]
body_sweep=.20
robot=1.25
reserve=.25

for name,expected in prior["hashes"].items():
    with open(name,"rb") as f:
        if hashlib.file_digest(f,"sha256").hexdigest()!=expected:
            raise ValueError(f"scene changed: {name}")

def line(a,b,step=.042):
    return np.linspace(a,b,1+max(1,math.ceil(math.dist(a,b)/step)))

meshes=[]
for p in [*sorted((ARENA/"meshes").glob("*.stl")),WORLD.parent/"meshes"/"arena_safety_net.obj"]:
    ts=trimesh.load_mesh(p,process=False).triangles
    lo,hi=ts.min(axis=1),ts.max(axis=1)
    focus=((hi>=[12.75,6.10,.31])&(lo<=[25.62,8.50,3.25])).all(axis=1)
    meshes.append((p.name,ts[focus],lo[focus],hi[focus]))

def hit(ts,mid,w):
    v=ts-mid
    edges=[v[:,1]-v[:,0],v[:,2]-v[:,1],v[:,0]-v[:,2]]
    axes=[np.cross(edges[0],edges[1]),*(np.cross(e,b) for e in edges for b in np.eye(3))]
    mask=np.ones(len(v),bool)
    for ax in axes:
        proj=np.einsum("nki,ni->nk",v,ax)
        radius=abs(ax)@w
        mask&=(proj.min(axis=1)<=radius)&(proj.max(axis=1)>=-radius)
        if not mask.any(): return False
    return bool(mask.any())

def collisions(a,b,xy,z):
    w=np.array([xy,xy,z])
    low=np.minimum(a,b)-w
    high=np.maximum(a,b)+w
    q=line(a,b)
    hits=[]
    for name,ts,lo,hi in meshes:
        i=((lo<=high)&(hi>=low)).all(axis=1)
        ts,lo,hi=ts[i],lo[i],hi[i]
        for p,n in zip(q,q[1:]):
            l=np.minimum(p,n)-w
            u=np.maximum(p,n)+w
            i=((lo<=u)&(hi>=l)).all(axis=1)
            if i.any() and hit(ts[i],(l+u)/2,(u-l)/2):
                hits.append(name)
                break
    return hits

def terrain(a,b,xy):
    q=line(a,b)
    ix=np.abs(gx[:,None]-q[:,0]).argmin(axis=0)
    iy=np.abs(gy[:,None]-q[:,1]).argmin(axis=0)
    r=math.ceil(xy/.08)
    top=np.maximum.reduce([ground[ix+i,iy+j] for i in range(-r,r+1) for j in range(-r,r+1)])
    return q,top

# The lift and first turn are a cleared H-pad departure zone. Public traffic is
# treated as a geometric height assumption on the main corridor only.
if (result:=collisions(anchor,cruise,.125,.14)):
    raise SystemExit(f"vertical climb does not clear the H-pad: {result}")
direct_hits=collisions(cruise,np.r_[hover[:2],3.],.23,.20)

routes=[]
for y in (6.32,6.40,6.48,6.56,6.64,6.72):
    turn=np.array([anchor[0],y,3.])
    if collisions(cruise,turn,.16,.17):
        continue
    for exit_x in (13.40,13.58,13.78,13.98,14.18):
        exit=np.array([exit_x,y,3.])
        if collisions(turn,exit,.19,.20):
            continue
        departure=math.dist(cruise,turn)+math.dist(turn,exit)
        direction=hover[:2]-exit[:2]; direction/=np.linalg.norm(direction)
        drop=np.r_[exit[:2]+direction*(7.8-departure),3.]
        if collisions(exit,drop,.22,body_sweep):
            continue
        q1,h1=terrain(exit,drop,.22)
        for gate_x in (24.18,24.32,24.46):
            # Keep cruise, descent and terminal approach on one straight XY line.
            gate_y=y+(hover[1]-y)*(gate_x-exit[0])/(hover[0]-exit[0])
            gate=np.array([gate_x,gate_y,2.10])
            if collisions(drop,gate,.22,body_sweep):
                continue
            q2,h2=terrain(drop,gate,.22)
            gaps=[float(np.min(q[:,2]-h-body_sweep-robot)) for q,h in ((q1,h1),(q2,h2))]
            if min(gaps)<reserve or collisions(gate,hover,.22,body_sweep):
                continue
            q=np.vstack([q1,q2[1:]])
            gaps_plot=q[:,2]-np.r_[h1,h2[1:]]-body_sweep-robot
            key=departure+math.dist(exit[:2],hover[:2])-.25*min(gaps)
            routes.append((key,turn,exit,drop,gate,q,np.r_[h1,h2[1:]],gaps_plot,gaps))
if not routes:
    raise SystemExit(f"no 3 m route; direct sweep hits {direct_hits}")
_,turn,exit,drop,gate,samples,floor,gap,mins=min(routes,key=lambda x:x[0])
assert not collisions(hover,back,.17,.16)
assert not collisions(back,touch+[0,0,.135],.19,.085)
route=np.vstack([anchor,cruise,turn,exit,drop,gate,hover])
distance=float(sum(math.dist(a,b) for a,b in zip(route,route[1:])))
length_xy=np.linalg.norm(np.diff(route[:,:2],axis=0),axis=1)
result=dict(status="offline_only_no_flight",candidate_count=len(routes),
    nodes=dict(zip(("hpad_after_handoff","cruise_top","south_turn","south_exit","descent_start","terminal_gate","hover"),
                   route.tolist())),plate=plate.tolist(),retreat=back.tolist(),touchdown=touch.tolist(),
    cruise_height_enu_m=3.,cruise_straight_m=math.dist(exit,drop),
    horizontal_after_climb_to_descent_m=float(length_xy[:4].sum()),
    outbound_length_m=distance,
    board_dwell_s=5.,board_radius_m=.70,board_distance_m=math.dist(plate,hover),
    robot_assumption_height_m=robot,vertical_aircraft_and_tracking_reserve_m=body_sweep,
    minimum_extra_gap_m=reserve,calculated_minimum_gap_m=float(min(gap)),
    main_cruise_minimum_gap_m=mins[0],descent_minimum_gap_m=mins[1],
    direct_from_hpad_mesh_hits=direct_hits,
    flags=dict(hpad_climb_static_clearance=True,departure_static_clearance=True,
               cruise_static_clearance=True,descent_static_clearance=True,
               terminal_static_clearance=True,retreat_static_clearance=True,
               dynamic_avoidance_validated=False,terminal_requires_clear_ground_area=True),
    survey_assets_sha256=prior["hashes"])
(HERE/"route_design.json").write_text(json.dumps(result,indent=2)+"\n")
np.savez(HERE/"height_profile.npz",points=samples,top=floor,net_gap=gap)
print(json.dumps({k:v for k,v in result.items() if k!="survey_assets_sha256"},indent=2))
