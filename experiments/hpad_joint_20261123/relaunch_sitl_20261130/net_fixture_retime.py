"""Replay the same geometric prefix faster with consistently recomputed IMU."""
import argparse
import csv
import json
from pathlib import Path
import shutil

from net_ab import replay_all, check_visual_only
from net_fixture import STOP, IMU_HZ, imu_at


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("source",type=Path)
    ap.add_argument("output",type=Path)
    ap.add_argument("--rate",type=float,default=2.1)
    a=ap.parse_args()
    source=a.source.resolve()
    out=a.output.resolve()
    if not 1 < a.rate <= 3:
        ap.error("fixture rate must be between 1 and 3")
    out.mkdir(parents=True,exist_ok=False)
    rec=out/"recording"
    prefix=source/"recording"
    rec.mkdir()
    for filename in ("complete.txt","format.txt","events.csv","settings.yaml"):
        shutil.copyfile(prefix/filename,rec/filename)
    for side in ("left","right"):
        (rec/side).symlink_to(prefix/side,target_is_directory=True)
    cfg=json.loads((source/"fixture.json").read_text())
    pose=cfg["stationary_pose_enu_xyz_rpy"]
    stop=STOP/a.rate
    with (prefix/"stereo.csv").open(newline="") as f, (rec/"stereo.csv").open("w") as fo, (rec/"imu.csv").open("w") as io:
        frames=csv.DictWriter(fo,lineterminator="\n",fieldnames=("index","timestamp","left","right","imu_count"))
        imus=csv.writer(io,lineterminator="\n")
        frames.writeheader()
        imus.writerow(("frame","timestamp","ax","ay","az","gx","gy","gz"))
        sample=0
        gravity=imu_at(STOP+1,pose)[:3]
        for row in csv.DictReader(f):
            old=float(row["timestamp"])
            new=old/a.rate if old<=STOP else stop+old-STOP
            count=0
            while sample/IMU_HZ<=new:
                t=sample/IMU_HZ
                vals=imu_at(t*a.rate,pose)
                scale=a.rate if t<stop else 1.
                if t<stop:
                    vals0=imu_at(t*a.rate,pose, include_accel=False)
                    vals=[*((vals[i]-vals0[i])*scale**2+vals0[i] for i in range(3)),
                          *(vals[i]*scale for i in range(3,6))]
                else:
                    vals=[*gravity,0.,0.,0.]
                imus.writerow((int(row["index"]),t,*vals))
                sample+=1
                count+=1
            frames.writerow(row | {"timestamp":new,"imu_count":count})
    cfg.update(prefix_rate=a.rate, prefix_retimed_from=source.name,
               limitation="same geometry, analytical retimed IMU, identical for all branches; no contact vibration")
    (out/"fixture.json").write_text(json.dumps(cfg,indent=2)+"\n")
    original,hidden=source/"original_frames",source/"hidden_frames"
    check_visual_only(original,hidden)
    return replay_all(rec,out,original,hidden,stop,cfg,1.0)


if __name__=="__main__":
    raise SystemExit(main())
