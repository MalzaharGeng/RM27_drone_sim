"""Infer the Tag inputs that reproduce recorded H-pad setpoint changes."""
import bisect,json,math,sys
from pathlib import Path
d=Path(sys.argv[1])
load=lambda p:[json.loads(l) for l in (d/p).open()]
E=load('timeline.jsonl'); S=load('setpoints.jsonl'); Q=load('down_tag_quality.jsonl')
F=[x for x in load('feedback.jsonl') if x['event']=='local_position']
reg=next(x for x in E if x["event"]=="hpad_position_frame_registered")
o=reg["enu_pad"];s,c=math.sin(reg["yaw_delta"]),math.cos(reg["yaw_delta"])
ts=[p["mono_s"] for p in F]; qt=[x["rx_mono_us"]/1e6 for x in Q]
S=[a for a in S if a["phase"]=="TAG_ACQUIRE"]
last=None; steps=[]
for a in S:
 xy=a["ned"][:2]
 if xy==last:continue
 last=xy
 i=bisect.bisect_right(qt,a["mono_s"])
 j=bisect.bisect_right(ts,a["mono_s"])
 cand=[]
 for q in Q[max(0,i-5):i]:
  if q["velocity"] is None:continue
  for p in F[max(0,j-5):j]:
   dt=a["sim_s"]-q["exposure_us"]/1e6
   n,e,z=p["velocity"]; v=(c*e-s*n,c*n+s*e,-z)
   ex,ny=[z-(a+dt*b) for z,a,b in zip((13.116631,7.032968),q["xyz"],v)]
   dx=(c*ny-s*ex,s*ny+c*ex)
   actual=p["ned"][:2]; target=tuple(x+y for x,y in zip(actual,dx))
   cand.append((math.dist(xy,target),a["mono_s"]-q["rx_mono_us"]/1e6,dt,q["exposure_us"],a["sim_s"]))
 if cand:
  guess=min(cand);steps.append(guess);print(tuple(round(x,6) for x in guess))
print("matched count",len([a for a in steps if a[0]<.0002]), "max interval", max((a[4]-b[4] for a,b in zip(steps[1:],steps)),default=0))
