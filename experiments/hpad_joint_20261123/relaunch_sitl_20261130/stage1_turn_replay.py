"""Compare stopped-turn tracking against a model fitted to one prior SITL log."""
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np

from f04_cruise3 import CruiseRoute, STOP_TOLERANCE_V, STOP_TOLERANCE_XY, TRACKING_CONTROL


def fit_response(rows):
    ts=np.array([float(r["time_s"]) for r in rows])
    ts-=ts[0]
    speed=-np.array([float(r["north_truth_speed_m_s"]) for r in rows])
    request=-np.array([float(r["north_px4_velocity_target_reconstructed_m_s"]) for r in rows])
    dt=np.diff(ts)
    slopes=np.diff(speed)/dt
    vel=speed[:-1]
    best=None
    for lag in np.arange(0.,.26,.01):
        src=np.interp(ts[:-1]-lag,ts,request)
        x=np.c_[src,vel,np.ones(len(src))]
        co=np.linalg.lstsq(x,slopes,rcond=None)[0]
        if co[0]<=0 or co[1]>=0:
            continue
        pred=x@co
        mean=float(np.mean((pred-slopes)**2))
        if best is None or mean<best[0]:
            best=mean,float(lag),co
    mse,lag,co=best
    return dict(lag_s=lag,input_coefficient=float(co[0]),speed_coefficient=float(co[1]),
                acceleration_bias_m_s2=float(co[2]),acceleration_rms_error_m_s2=math.sqrt(mse),
                truth_peak_m_s=float(max(speed)))


def model_leg(leg,fit,*,tracker,measurement_bias=.021,lag_margin=0.):
    dt=.025
    y=leg.start[1]
    v=.009
    speed=0.
    lag=round((fit["lag_s"]+lag_margin)/dt)
    fifo=[0.]*lag
    largest_error=0.
    peak_speed=0.
    outside_at=None
    stopped_for=0.
    goal=leg.start
    gains=TRACKING_CONTROL["px4_position_gain_xy_s_inv"]
    count=0
    for count in range(1,1201):
        estimated=(leg.start[0],y+measurement_bias,leg.start[2])
        if tracker:
            cmd=leg.track(estimated,(0.,-v,0.),speed,dt)
            goal,ff,speed=cmd.point,cmd.feedforward,cmd.speed
        else:
            goal,ff,speed=leg.advance(goal,speed,dt)
        demanded=-(ff[1]+gains*(goal[1]-estimated[1]))
        fifo.append(demanded)
        applied=fifo.pop(0)
        accel=fit["input_coefficient"]*applied+fit["speed_coefficient"]*v+fit["acceleration_bias_m_s2"]
        y-=v*dt+.5*accel*dt*dt
        v+=accel*dt
        deviation,_=leg.error((leg.start[0],y,leg.start[2]))
        largest_error=max(largest_error,deviation)
        peak_speed=max(peak_speed,abs(v))
        if deviation>leg.limit and outside_at is None:
            outside_at=count*dt
        if abs(estimated[1]-leg.end[1])<=STOP_TOLERANCE_XY and abs(v)<=STOP_TOLERANCE_V:
            stopped_for+=dt
            if stopped_for>=.25:
                break
        else:
            stopped_for=0.
    return dict(peak_speed_m_s=peak_speed,maximum_sweep_deviation_m=largest_error,
                did_settle=stopped_for>=.25,first_outside_s=outside_at,elapsed_s=count*dt)


def replay(file):
    with file.open() as f:
        rows=list(csv.DictReader(f))
    fit=fit_response(rows)
    leg=CruiseRoute.read().legs[1]
    out=dict(scope="offline one-axis model; no PX4 commands or simulation",
             baseline=fit,previous_model=model_leg(leg,fit,tracker=False),
             measured_tracker=model_leg(leg,fit,tracker=True),
             additional_lag_model=model_leg(leg,fit,tracker=True,measurement_bias=.032,lag_margin=.12),
             stress_model=model_leg(leg,fit,tracker=True,measurement_bias=.04,lag_margin=.16))
    for k in ("measured_tracker","additional_lag_model","stress_model"):
        assert out[k]["did_settle"] and out[k]["first_outside_s"] is None, out
    return out


if __name__=="__main__":
    print(json.dumps(replay(Path(sys.argv[1])),indent=2))
