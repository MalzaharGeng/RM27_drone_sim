"""Rasterize the original f04 collision meshes for offline route search."""
from pathlib import Path
import sys
import numpy as np
import trimesh

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
sys.path.insert(0,str(ROOT))
from check_f04_clearance import ARENA

step=.08
x0,y0=12.48,5.2
xs=np.arange(x0,25.76+step/2,step)
ys=np.arange(y0,10.96+step/2,step)
meshes=[*sorted((ARENA/"meshes").glob("*.stl")),
        ROOT.parent/"hangar_front_tag"/"meshes"/"arena_safety_net.obj"]
buffer=np.full((len(xs),len(ys)),.019)
for p in meshes:
    t=trimesh.load_mesh(p,process=False).triangles
    mn,mx=t.min(axis=1),t.max(axis=1)
    ix=(mn[:,0]<=xs[-1]+step)&(mx[:,0]>=xs[0]-step)&(mn[:,1]<=ys[-1]+step)&(mx[:,1]>=ys[0]-step)
    t,mn,mx=t[ix],mn[ix],mx[ix]
    print(p.name,len(t),flush=True)
    for row,x in enumerate(xs):
        eligible=(mn[:,0]<=x+step*.5)&(mx[:,0]>=x-step*.5)
        if not eligible.any(): continue
        tr,lo,hi=t[eligible],mn[eligible],mx[eligible]
        # Conservative: use each triangle's maximum elevation at all cells its
        # horizontal bounding box touches, then exactly inspect chosen sweeps.
        y=(lo[:,1,None]<=ys+step*.5)&(hi[:,1,None]>=ys-step*.5)
        buffer[row]=np.maximum(buffer[row],np.max(np.where(y,hi[:,2,None],.019),axis=0))
np.savez(HERE/"terrain.npz",x=xs,y=ys,height=buffer)
for y in np.arange(5.6,10.7,.4):
 j=np.argmin(abs(ys-y))
 print(round(y,1),*[round(max(buffer[(xs>=x)&(xs<x+.5),j]),2) for x in np.arange(13,25.51,.5)])
