"""Compare constrained south exits and diagonal climbs on the frozen f04 meshes."""
import hashlib
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
import trimesh

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
sys.path.insert(0,str(ROOT))
from check_f04_clearance import ARENA, WORLD, MODEL

field=np.load(HERE/"terrain.npz")
xs,ys,h=(field[k] for k in ("x","y","height"))
grid=.08
start=np.array([13.115,6.985,2.39])
plate=np.fromstring(ET.parse(WORLD).findtext(".//model[@name='enemy_base_small_armor_pnp']/pose"),sep=" ")[:3]
goal=np.array([25.00,8.065,1.60])
landing=np.array([24.52,8.065,goal[2]])
touch=np.array([24.52,8.065,.354])
# Static ground-vehicle overflight assumption, not a moving-object detector.
robot_height=.60
robot_margin=.24
tracking=(.185,.24,.24,.23)
vertical=(.16,.23,.23,.23)
tracked_xy_margin=.12
high_limit=2.75
paths=[WORLD,ARENA/"model.sdf",MODEL,MODEL.parent.parent/"gabel_airframe"/"meshes"/"gabel_collision.stl",*sorted((ARENA/"meshes").glob("*.stl")),
       WORLD.parent/"meshes"/"arena_safety_net.obj"]

def profile(a,b,delta=.055):
    return np.linspace(a,b,1+max(1,math.ceil(math.dist(a,b)/delta)))

def terrain(a,b,r):
    q=profile(a,b)
    i=np.argmin(abs(xs[:,None]-q[:,0]),axis=0)
    j=np.argmin(abs(ys[:,None]-q[:,1]),axis=0)
    k=math.ceil(r/grid)
    tops=np.max([h[np.clip(i+dx,0,len(xs)-1),np.clip(j+dy,0,len(ys)-1)]
                 for dx in range(-k,k+1) for dy in range(-k,k+1)],axis=0)
    return float(np.min(q[:,2]-tops))

def est(a,b):
    return max(math.dist(a[:2],b[:2])/.46,abs(b[2]-a[2])/.29)

candidate=[]
for y in (6.32,6.44,6.56,6.64,6.72):
 for e in (13.115,13.38,13.68,13.98,14.28):
  for z in (2.35,2.46,2.57,2.68,2.75):
   for m in (17.1,17.7,18.3,19.0,19.8):
    for mid_height in (1.72,1.85,1.98,2.11,2.29):
     a=np.array([13.115,y,z])
     b=np.array([e,y,z])
     c=np.array([m,y+(8.065-y)*((m-e)/(25.00-e)),mid_height])
     if min(terrain(b,c,.21),terrain(c,goal,.19))<robot_height+robot_margin:continue
     points=[start,a,c,goal] if math.dist(a,b)<.01 else [start,a,b,c,goal]
     peak=max(p[2] for p in points)
     if peak>high_limit:continue
     scores=[est(p,q) for p,q in zip(points,points[1:])]
     # Trapezoidal movement and the deceleration reserve at each verified turn.
     score=sum(scores)+.65*sum(math.dist(p[:2],q[:2])>.45 for p,q in zip(points,points[1:]))
     score+=.16*sum(t*(float(p[2])+float(q[2]))/2 for t,p,q in zip(scores,points,points[1:]))
     candidate.append((score,points))
candidate.sort(key=lambda x:x[0])
print("raster-feasible candidates",len(candidate),flush=True)

# Exact triangle-box SAT on each continuous linear sweep. Horizontal and
# vertical tolerances here include body envelope and allowed tracking offset.
def sat(ts,center,half):
    ts=ts-center
    edges=(ts[:,1]-ts[:,0],ts[:,2]-ts[:,1],ts[:,0]-ts[:,2])
    basis=np.eye(3)
    viable=np.ones(len(ts),dtype=bool)
    for a in (np.cross(edges[0],edges[1]),*(np.cross(e,v) for e in edges for v in basis)):
        if not len(ts):return False
        # All axes were built for the original candidate list; accumulate mask.
        prod=np.einsum("nki,ni->nk",ts,a)
        rad=np.abs(a)@half
        mask=(prod.min(axis=1)<=rad)&(prod.max(axis=1)>=-rad)
        viable=viable & mask
        if not viable.any():return False
    return bool(viable.any())

def exact(mesh,a,b,xy,z):
    t,mn,mx=mesh
    box=np.array([xy,xy,z])
    low=np.minimum(a,b)-box
    top=np.maximum(a,b)+box
    hits=((mn<=top)&(mx>=low)).all(axis=1)
    t,mn,mx=t[hits],mn[hits],mx[hits]
    q=profile(a,b)
    for p,n in zip(q,q[1:]):
        lo=np.minimum(p,n)-box
        hi=np.maximum(p,n)+box
        selected=((mn<=hi)&(mx>=lo)).all(axis=1)
        if selected.any() and sat(t[selected],(lo+hi)/2,(hi-lo)/2):return False
    return True

meshes=[]
for p in paths[4:]:
    t=trimesh.load_mesh(p,process=False).triangles
    lo,hi=t.min(axis=1),t.max(axis=1)
    focus=((hi>=[12.86,6.2,.31])&(lo<=[25.48,8.5,2.8])).all(axis=1)
    meshes.append((t[focus],lo[focus],hi[focus]))

def clear(a,b,r,z=.16):
    return all(exact(m,a,b,r,z) for m in meshes)

if not clear(goal,landing,.17,.16):
    raise SystemExit("plate retreat intersects static structure")
# Ground contact exempt only at the bottom surface around the surveyed floor.
if not clear(landing,touch+[0,0,.135],.19,.085):
    raise SystemExit("selected landing swept column intersects a structure")
picked=None
from collections import Counter
from functools import lru_cache
fail=Counter()
@lru_cache(maxsize=None)
def verified(a,b,xy,z):
    return clear(np.array(a),np.array(b),xy,z)
for score,points in candidate:
    margins=tracking[:len(points)-1]
    stages=[verified(tuple(p),tuple(q),xy,z) for p,q,xy,z in zip(points,points[1:],margins,vertical)]
    if sum(fail.values())<5:
        print(stages,[p.tolist() for p in points],flush=True)
    fail[tuple(stages)]+=1
    if all(stages):
        picked=score,points
        break
if picked is None:raise SystemExit(f"no exact-clear route under bounds: {fail}")
score,p=picked
report=dict(verified=True,profile="f04_low_diagonal",ordered_mission=[
 dict(enu=q.tolist(),tracking_margin_m=margin,vertical_sweep_m=z) for q,margin,z in zip(p[1:],tracking,vertical)],
 start_center_enu=start.tolist(),max_start_xy_error_m=.10, max_start_z_error_m=.08,
 plate_center_enu=plate.tolist(),hover_enu=goal.tolist(),landing_hover_enu=landing.tolist(),
 landing_body_z_m=float(touch[2]),retreat_tracking_margin_m=.17, board_distance_max_m=.70,
 board_dwell_s=5., cruise_xy_m_s=.46, cruise_z_m_s=.29, max_accel_m_s2=.40,
 maximum_target_altitude_enu_m=max(float(q[2]) for q in p),
 reference_travel_s=sum(est(a,b) for a,b in zip(p,p[1:])),
 route_length_m=sum(math.dist(a,b) for a,b in zip(p,p[1:])),
 clearance_certification="static original mesh conservative raster then continuous triangle swept-box SAT",
 overflight_min_above_raster_terrain_m=min(*(terrain(a,b,.19 if np.array_equal(b,goal) else .25) for a,b in zip(p[-3:],p[-2:]))),
 overflight_assumed_ground_robot_height_m=robot_height,overflight_reserve_m=robot_margin,
 hashes={str(q):hashlib.file_digest(q.open("rb"),"sha256").hexdigest() for q in paths})
with (HERE/"route.json").open("x") as f:
    json.dump(report,f,indent=2)
    f.write("\n")
print(json.dumps({k:v for k,v in report.items() if k!="hashes"},indent=2))
