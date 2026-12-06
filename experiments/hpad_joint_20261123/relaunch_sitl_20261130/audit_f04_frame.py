"""Check the historical and current H-pad coordinate convention offline."""
import argparse
import csv
import json
import math
from pathlib import Path
import statistics

import numpy as np

from hpad_frame import HpadFrame
from hpad_registration import reference

HERE=Path(__file__).resolve().parent
OLD=HERE.parent/"outbound_sitl"/"runs"/"auto_kf_dual_outbound_ground60_isolated_a03"


def identity(value):
    return tuple(identity(x) for x in value) if isinstance(value,list) else value


def events(path):
    with path.open() as f:
        return [json.loads(row) for row in f]


def check(directory):
    timeline=events(directory/"timeline.jsonl")
    ground=next(x for x in timeline if x["event"]=="flight_reference")
    registration=next(x for x in timeline if x["event"]=="hpad_position_frame_registered")
    cfg=json.loads((HERE/"f04_acceptance.json").read_text())
    orig=(*ground["tag_xy_enu"],cfg["hpad_model_ground_z_m"])
    ep=identity(registration["epoch"])
    frame=HpadFrame(orig,registration["px4_pad_ned"],ground["yaw_transform"],ep)
    feedback=events(directory/"feedback.jsonl")
    fitted=[x for x in feedback if x["event"]=="hpad_registration_sample"
            and x["mono_s"]<=registration["mono_s"] and identity(x["epoch"])==ep]
    deltas=[]
    for x in fitted:
        recovered=HpadFrame.from_observation(survey_origin=orig,local_ground_down=frame.ned_origin[2],
                                              stereo_enu=x["enu"],vision_ned=(*x["vision_xy"],0.),
                                              yaw_delta=frame.yaw_delta,epoch=ep)
        deltas.append(math.dist(x["px4_pad_xy"],recovered.ned_origin[:2]))
    if not fitted or max(deltas)>1e-8:
        raise ValueError("registration replay did not match")
    with (directory/"truth.csv").open() as f:
        truth=np.array([[int(row["sim_us"])/1e6,*[float(row[k]) for k in ("x","y","z")]]
                        for row in csv.DictReader(f)])
    hold=[]
    for x in feedback:
        if (x["event"]!="bootstrap" or x["t"]<=registration["sim_s"]+.22 or not x["ekf_healthy"]
                or identity(x["horizontal_reset"])!=ep or x["local_age_s"]>.20):
            continue
        local=frame.to_enu(x["local_ned"],epoch=ep)
        actual=[float(np.interp(x["t"],truth[:,0],truth[:,i])) for i in range(1,4)]
        hold.append((math.dist(local[:2],x["enu"][:2]),math.dist(local[:2],actual[:2])))
    if len(hold)<20:
        raise ValueError("not enough withheld active samples to check the transform")
    site=[*cfg["board_hover_enu_m"]]
    target=frame.to_ned(site,epoch=ep)
    err=math.dist(frame.to_enu(target,epoch=ep),site)
    heading_err=abs(math.remainder(frame.yaw_to_ned(ground["tag_yaw_enu"],epoch=ep)-ground["yaw_px4"],math.tau))
    stereo,truth_errors=zip(*hold)
    return dict(run=directory.name,frame_epoch=ep,old_unreliable_xy_offset_m=registration["shift_xy_m"],
                registration_samples=len(fitted),registration_model_fit_scatter_m=registration["fit_scatter_m"],
                registration_formula_max_difference_m=max(deltas),holdout_samples=len(hold),
                holdout_px4_vs_stereo_median_m=statistics.median(stereo),
                holdout_px4_vs_stereo_max_m=max(stereo),holdout_px4_vs_truth_max_m=max(truth_errors),
                board_target_enu=site,board_target_ned=target,board_roundtrip_error_m=err,heading_error_rad=heading_err,
                checked=max(stereo)<.26 and err<1e-9 and heading_err<1e-8)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    parser.add_argument("runs",nargs="+",type=Path)
    a=parser.parse_args()
    old=reference(OLD)  # Read-only; the historic JSON and original ULog remain intact.
    runs=[check(d) for d in a.runs]
    result=dict(scope="offline coordinate replay; no simulation or control output",
                historical_run=str(OLD),historical=old,current=runs,
                verified=all(r["checked"] for r in runs))
    with a.output.open("x") as f:
        json.dump(result,f,indent=2,allow_nan=False)
        f.write("\n")
    print(json.dumps(result,indent=2))
    raise SystemExit(int(not result["verified"]))
