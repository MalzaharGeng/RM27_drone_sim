"""Opt-in flight timing experiment for the loopback-only f04 SITL launcher."""
from dataclasses import replace
import math

STRAIGHT_CAP = .75
OUT_PASS = .18
RETURN_PASS = .25
TRIM_OUT = .20
TRIM_RETURN = .35
MID_CLIMB = .28
BASE_CLIMB = .22
YAW_BASE = .14
YAW_FAST = .18

def lerp(a,b,l):
    return tuple(x+(y-x)*l for x,y in zip(a,b,strict=True))

def trim(from_point,corner,d):
    L=math.dist(from_point,corner)
    if not 0<d<L:
        raise ValueError("invalid route join")
    return lerp(corner,from_point,d/L)

def outbound(legs):
    up,south,near,straight,gate,hover=legs
    assert [v.name for v in legs]==["cruise_top","south_turn","south_exit","descent_start","terminal_gate","hover"]
    assert up.end == south.start and south.end == near.start and near.end == straight.start
    low=lerp(up.start,south.end,.5)
    # Split one continuous diagonal at its midpoint to preserve the original
    # phase and board-camera indices. Do not stop at that internal point.
    upper=replace(up,end=low,xy=.22,exit_speed=.22)
    lower=replace(south,start=low,z=up.z*.96)
    at,final=trim(near.start,near.end,TRIM_OUT),trim(straight.end,near.end,TRIM_OUT)
    short=replace(near,end=at,exit_speed=OUT_PASS)
    connector=replace(short,start=at,end=final,name="south_connector",xy=OUT_PASS)
    long=replace(straight,start=final,xy=STRAIGHT_CAP)
    return (upper,lower,short,long,gate,hover),connector

def inbound(legs):
    leave,climb,west,south,corner,top=legs
    assert climb.name=="climb_corridor" and west.name=="west_cruise" and climb.end==west.start
    at,final=trim(climb.start,climb.end,TRIM_RETURN),trim(west.end,climb.end,TRIM_RETURN)
    blend=replace(climb,start=at,end=final,name="return_crest",xy=RETURN_PASS,
                  exit_speed=RETURN_PASS,brake_m=0.)
    return (leave,replace(climb,end=at,exit_speed=RETURN_PASS),blend,
            replace(west,start=final),south,corner,top)

def along_station(leg,point):
    delta=tuple(b-a for a,b in zip(leg.start,leg.end,strict=True))
    length=math.hypot(*delta)
    return sum((x-a)*d for x,a,d in zip(point,leg.start,delta,strict=True))/length

def can_join(leg,following,point,velocity,*,speed_cap):
    if not following.contains(point):
        return False
    if abs(point[2]-leg.end[2])>.055:
        return False
    return along_station(leg,point)>=math.dist(leg.start,leg.end) and math.hypot(*velocity)<=speed_cap

def carry_horizontal(leg,following,speed):
    def fraction(r):
        return math.dist(r.start[:2],r.end[:2])/math.dist(r.start,r.end)
    return max(0.,speed)*fraction(leg)/fraction(following)

def climb_ramp(t,target):
    start=min(target,.15)
    middle=max(0.,target-start-.30)
    t=max(0.,t)
    if t<=start/BASE_CLIMB:
        return t*BASE_CLIMB
    t-=start/BASE_CLIMB
    if t<=middle/MID_CLIMB:
        return start+t*MID_CLIMB
    return min(target,start+middle+(t-middle/MID_CLIMB)*BASE_CLIMB)

def yaw_cap(recovery,drift):
    if (recovery.braking_room_m is not None and recovery.braking_room_m>=.065
            and recovery.camera_speed_m_s is not None and recovery.camera_speed_m_s<=.065
            and drift is not None and drift<=.030 and recovery.yaw_rate_scale>=.99):
        return YAW_FAST
    return YAW_BASE
