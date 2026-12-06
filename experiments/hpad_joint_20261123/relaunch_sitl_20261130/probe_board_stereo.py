"""Render archived board-side poses in the unchanged dual arena, without PX4."""
import argparse
import copy
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid
import xml.etree.ElementTree as ET

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
EXP = HERE.parent
ROOT = EXP.parents[1]
WORLD = EXP/"hangar_front_tag/rm27_hangar_front_tag.sdf"
MODEL = ROOT/"rm27_sim/models/drone_harrier/model.sdf"


def rpy(q):
    x, y, z, w = q
    return (math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)),
            math.asin(max(-1, min(1, 2*(w*y-z*x)))),
            math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))


def truth_at(d, sim_us):
    with (d/"truth.csv").open(newline="") as f:
        t = min(csv.DictReader(f), key=lambda r:abs(int(r["sim_us"])-sim_us))
    return [float(t[k]) for k in "xyz"] + list(rpy([float(t["q"+k]) for k in "xyzw"]))


def make_scene(out, hide_safety_net=False, fixed_pose=None, arena_views=False, ground_views=False):
    runs = EXP/"outbound_sitl/runs"
    a = runs/"auto_kf_dual_outbound_ground60_a01"
    b = runs/"auto_kf_dual_outbound_ground60_isolated_a03"
    a_audit = json.loads((a/"outbound_audit.json").read_text())["metrics"]
    b_audit = json.loads((b/"outbound_audit.json").read_text())["metrics"]
    views = {
        "board_hover": truth_at(a, a_audit["offboard_sim_us"][1]-500_000),
        "ground_tilt": truth_at(a, a_audit["disarm_sim_us"]+2_000_000),
        "ground_upright": truth_at(b, b_audit["disarm_sim_us"]+500_000),
    }
    if fixed_pose is not None:
        views = {"fixed_ground": fixed_pose}
    if arena_views:
        start, end = a_audit["offboard_sim_us"]
        hangar = truth_at(a, 0)
        west = [*hangar[:5], hangar[5] + math.pi]
        views = {
            "hangar_east": hangar,
            "hangar_west": west,
            "mid_route": truth_at(a, (start + end) // 2),
            "board_hover": views["board_hover"],
            "post_flip": truth_at(HERE / "evidence/board_map_run_b01/post_flip_trace", 0),
            **({n: views[n] for n in ("ground_tilt", "ground_upright")} if ground_views else {}),
        }
    doc = ET.parse(WORLD)
    world = doc.getroot().find("world")
    aircraft = [p for p in world.findall("include") if p.findtext("name") == "Drone-Harrier"]
    if len(aircraft) != 1:
        raise ValueError("expected one archived aircraft")
    world.remove(aircraft[0])
    if hide_safety_net:
        link = world.find("model[@name='arena_safety_net']/link")
        visuals = link.findall("visual")
        if not visuals:
            raise ValueError("expected the safety net visual")
        for visual in visuals:
            link.remove(visual)
    model = ET.parse(MODEL).getroot().find("model")
    fov = None
    for name, pose in views.items():
        m = ET.SubElement(world, "model", {"name":name})
        ET.SubElement(m,"static").text="true"
        ET.SubElement(m,"pose").text=" ".join(map(str,pose))
        ET.SubElement(m,"link",{"name":"base_link"})
        for s in ("left","right"):
            old = model.find(f"link[@name='cam_{s}_link']")
            link = ET.SubElement(m,"link",{"name":f"cam_{s}_link"})
            link.append(copy.deepcopy(old.find("pose")))
            sensor = copy.deepcopy(old.find("sensor"))
            topic = sensor.find("topic")
            if topic is None:
                topic = ET.SubElement(sensor,"topic")
            topic.text=f"/rm27_probe/{name}/{s}"
            sensor.find("update_rate").text="10"
            link.append(sensor)
            fov = float(sensor.findtext("camera/horizontal_fov"))
    doc.write(out/"probe.sdf", encoding="utf-8", xml_declaration=True)
    return views, fov


def analysis_pair(left, right, horizontal_fov, net_mask=None):
    orb = cv2.ORB_create(nfeatures=1000)
    kp, ld = orb.detectAndCompute(left, None)
    kr, rd = orb.detectAndCompute(right, None)
    tentative = []
    if ld is not None and rd is not None:
        for pair in cv2.BFMatcher(cv2.NORM_HAMMING).knnMatch(ld, rd, k=2):
            if len(pair)!=2:
                continue
            x,y = pair
            l,r = kp[x.queryIdx].pt, kr[x.trainIdx].pt
            if x.distance < .75*y.distance and abs(l[1]-r[1]) <= 2 and l[0]-r[0] > 1:
                tentative.append((x.queryIdx,l[0]-r[0]))
    dp = np.array([d for _,d in tentative])
    depth = left.shape[1]/(2*math.tan(horizontal_fov/2))*.05/dp if len(dp) else []
    vis = cv2.drawKeypoints(left, kp, None, color=(75,110,235))
    for idx, _ in tentative:
        x,y = kp[idx].pt
        cv2.circle(vis, (round(x), round(y)), 2, (55,242,110), -1)
    summary = dict(left_keypoints=len(kp), right_keypoints=len(kr), stereo_matches=len(dp),
                     disparity_p10_med_p90_px=np.quantile(dp,[.1,.5,.9]).tolist() if len(dp) else None,
                     stereo_depth_p10_med_p90_m=np.quantile(depth,[.1,.5,.9]).tolist() if len(dp) else None)
    if net_mask is not None:
        def near_net(p):
            x,y = map(round,p.pt)
            return bool(net_mask[min(y, left.shape[0]-1),min(x,left.shape[1]-1)])
        summary.update(net_mask_fraction=float(np.count_nonzero(net_mask)/net_mask.size),
                       keypoints_near_net=sum(near_net(p) for p in kp),
                       matches_near_net=sum(near_net(kp[idx]) for idx, _ in tentative))
    return vis, summary


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("run", type=Path)
    ap.add_argument("--without-net", type=Path, metavar="ORIGINAL_PROBE",
                    help="hide only the safety net visual and compare against an existing original probe")
    ap.add_argument("--pose-run", type=Path, help="reconstruct one fixed pose from a run instead of the three archived views")
    ap.add_argument("--pose-us", type=int, help="simulation timestamp for --pose-run")
    ap.add_argument("--arena-views", action="store_true", help="compare five representative arena views")
    ap.add_argument("--ground-views", action="store_true", help="include tilted and upright ground poses in arena views")
    ap.add_argument("--sample-us", type=int, default=0, help="ignore stereo pairs before this simulation timestamp")
    args = ap.parse_args()
    if args.sample_us < 0:
        ap.error("--sample-us must be nonnegative")
    if args.ground_views and not args.arena_views:
        ap.error("--ground-views requires --arena-views")
    if (args.pose_run is None) != (args.pose_us is None):
        ap.error("provide both --pose-run and --pose-us")
    if args.arena_views and args.pose_run:
        ap.error("--arena-views cannot be combined with --pose-run")
    fixed = truth_at(args.pose_run, args.pose_us) if args.pose_run else None
    out = args.run.resolve()
    out.mkdir(parents=True, exist_ok=False)
    os.environ["GZ_PARTITION"] = "rm27_camera_probe_"+uuid.uuid4().hex
    for vendor in ("gz_transport_vendor","gz_msgs_vendor"):
        sys.path.insert(0,f"/opt/ros/lyrical/opt/{vendor}/lib/python")
    from gz.transport import Node
    from gz.msgs.image_pb2 import Image
    views, fov = make_scene(out, args.without_net is not None, fixed, args.arena_views, args.ground_views)
    node = Node()
    buffers = {name:{} for name in views}

    def cb(name, side):
        def observe(msg):
            data = buffers[name]
            if len(data) > 40:
                return
            us = msg.header.stamp.sec*1_000_000+msg.header.stamp.nsec//1000
            if us >= args.sample_us:
                data.setdefault(us,{})[side]=msg.SerializeToString()
        return observe

    for name in views:
        for side in ("left","right"):
            node.subscribe(Image,f"/rm27_probe/{name}/{side}",cb(name,side))
    with (out/"gazebo.log").open("w") as f:
        gz=subprocess.Popen(["gz","sim","-r","-s","--render-engine","ogre",str(out/"probe.sdf")],
                            stdin=subprocess.DEVNULL,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            deadline=time.monotonic()+65
            while time.monotonic()<deadline and gz.poll() is None:
                if all(any(len(p)==2 for p in tuple(v.values())) for v in buffers.values()):
                    break
                time.sleep(.2)
        finally:
            if gz.poll() is None:
                os.killpg(gz.pid,signal.SIGTERM)
                try:
                    gz.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(gz.pid,signal.SIGKILL)
                    gz.wait()

    def decode(data):
        msg = Image.FromString(data)
        enum = msg.DESCRIPTOR.fields_by_name["pixel_format_type"].enum_type
        pix = enum.values_by_number[msg.pixel_format_type].name
        raw = np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.step)
        if pix == "L_INT8":
            return raw[:,:msg.width]
        chans = 3 if pix in ("RGB_INT8","BGR_INT8") else 4 if pix in ("RGBA_INT8","BGRA_INT8") else None
        if chans is None:
            raise ValueError(f"unexpected pixel format: {pix}")
        v=raw[:,:msg.width*chans].reshape(msg.height,msg.width,chans)
        return cv2.cvtColor(v,getattr(cv2,"COLOR_"+pix.split("_")[0]+"2GRAY"))

    results={"scope":"reconstructed camera poses; offline ORB, not ORB-SLAM3 track logs"}
    for name, pose in views.items():
        complete = [(t,p) for t,p in buffers[name].items() if len(p)==2]
        if not complete:
            results[name]={"status":"NO_SYNCHRONIZED_PAIR"}
            continue
        t,pair=(min(complete) if args.sample_us else complete[-1])
        left,right=(decode(pair[side]) for side in ("left","right"))
        cv2.imwrite(str(out/(name+"_left.png")),left)
        cv2.imwrite(str(out/(name+"_right.png")),right)
        vis, diag = analysis_pair(left, right, fov)
        if args.without_net:
            original = [cv2.imread(str(args.without_net/(name+"_"+s+".png")),cv2.IMREAD_GRAYSCALE)
                        for s in ("left","right")]
            if any(frame is None for frame in original):
                raise ValueError("missing original probe frames")
            change = (cv2.absdiff(original[0], left) >= 8).astype(np.uint8)
            # Small tolerance for the edge of a visual feature. This estimates
            # overlap with net pixels, not semantic feature origin.
            mask = cv2.dilate(change, np.ones((7,7),np.uint8))
            cv2.imwrite(str(out/(name+"_net_mask.png")),mask*255)
            _, diag_orig = analysis_pair(*original, fov, net_mask=mask)
            diag["original_with_net"] = diag_orig
        cv2.imwrite(str(out/(name+"_features.png")),vis)
        results[name]=dict(status="OBSERVED",pose_enu_xyz_rpy=pose,image_stamp_sim_us=t,**diag)
    (out/"result.json").write_text(json.dumps(results,indent=2)+"\n")
    return int(not all(results[name]["status"]=="OBSERVED" for name in views))


if __name__ == "__main__":
    raise SystemExit(main())
