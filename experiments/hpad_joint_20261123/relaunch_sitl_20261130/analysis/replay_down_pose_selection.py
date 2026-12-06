"""Replay the rejected down-Tag poses from the 2026-12-04 precision landing."""
import argparse
import csv
import json
import math
from pathlib import Path
import sys
from xml.etree import ElementTree

import cv2
import numpy as np

CAND = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(CAND))
sys.path.insert(0,str(CAND.parent/"tag_bootstrap"))
from pose_geometry import DOWN
from stage2.acceptance import DOWN_TAG_MAX_REPROJECTION_PX
from stage2.continuous_down_pose import select_down_pose
from stage2.continuous_tag_descent import DescentWatch


def replay(directory):
    def records(name):
        with (directory/name).open() as handle:
            return [json.loads(line) for line in handle]
    with (directory/"tag_localizer.csv").open() as handle:
        images = {int(row["exposure_us"]):row for row in csv.DictReader(handle) if row["camera"]=="down"}
    timeline = records("timeline.jsonl")
    begin = next(row for row in timeline if row["event"]=="stage" and row["phase"]=="TAG_DESCEND")
    stop = next(row for row in timeline if row["event"]=="stage" and row.get("first_failure"))
    pause = next(row for row in reversed(timeline) if row["event"]=="down_tag_descent_paused")
    last = pause["last_exposure_us"]
    stop_us = round(stop["sim_s"]*1e6)
    watch = DescentWatch(start_us=round(begin["sim_s"]*1e6),exposure_us=last)
    model = CAND.parents[2]/"rm27_sim/models/drone_harrier/model.sdf"
    cam = ElementTree.parse(model).find(".//sensor[@name='ov9281_down']/camera")
    width,height = [int(cam.findtext("image/"+k)) for k in ("width","height")]
    focal = width/(2*math.tan(float(cam.findtext("horizontal_fov"))/2))
    k = np.array([[focal,0.,width/2],[0.,focal,height/2],[0.,0.,1.]])
    rw,tw,rc,tc,size = DOWN
    world_corners = size/2*np.array([[-1.,1.,0.],[1.,1.,0.],[1.,-1.,0.],[-1.,-1.,0.]])
    accepted = []
    for tag in records("down_tag_quality.jsonl"):
        stamp = tag["exposure_us"]
        if not last<stamp<=stop_us or tag["reprojection_px"]<=DOWN_TAG_MAX_REPROJECTION_PX:
            continue
        visual = [c for c in json.loads(images[stamp]["candidates"])
                  if c[0]<=DOWN_TAG_MAX_REPROJECTION_PX and c[2]<=5.]
        if len(visual)!=1:
            raise ValueError(f"expected one recorded visual solution at {stamp}")
        corners = np.array(tag["corners_px"])
        # Recover the rotation of the recorded IPPE branch from the image.
        _,rotations,translations,_ = cv2.solvePnPGeneric(
            world_corners,corners,k,None,flags=cv2.SOLVEPNP_IPPE_SQUARE)
        proposals = []
        for rv,tv in zip(rotations,translations,strict=True):
            wc = rw @ cv2.Rodrigues(rv)[0].T
            r = wc @ rc.T
            p = tw-wc @ tv.ravel()-r @ tc
            proposals.append((p,r))
        chosen = min(proposals,key=lambda x:math.dist(x[0],visual[0][3]))
        if math.dist(chosen[0],visual[0][3])>.001:
            raise ValueError(f"could not reconstruct the recorded visual branch at {stamp}")
        pose = select_down_pose(DOWN,corners,k,None,chosen,max_px=DOWN_TAG_MAX_REPROJECTION_PX)
        if pose is None or not watch.check(now_us=stamp,exposure_us=stamp).use_tag:
            raise ValueError(f"valid visual branch still rejected at {stamp}")
        accepted.append(dict(exposure_us=stamp,old_px=tag["reprojection_px"],selected_px=pose.reprojection_px))
    if not accepted:
        raise ValueError("no rejected poses in the replay window")
    old = DescentWatch(start_us=round(begin["sim_s"]*1e6),exposure_us=last)
    return dict(run=directory.name,frames=accepted,old_stop=old.check(now_us=stop_us,exposure_us=None).failure,
                new_stop=watch.check(now_us=stop_us,exposure_us=None).failure)


if __name__=="__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("run",type=Path)
    result = replay(cli.parse_args().run)
    print(json.dumps(result,indent=2))
    raise SystemExit(0 if result["old_stop"] and not result["new_stop"] else 1)
