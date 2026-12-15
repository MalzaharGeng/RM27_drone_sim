"""Check the reverse route against the frozen f04 collision meshes, offline."""
import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np
import trimesh

from prepare import CAND, EXP, ROOT, HISTORY, WORLD, digest
sys.path.insert(0,str(CAND))
from check_f04_clearance import ARENA, clip_triangles


def sweeping_hits(segments, files):
    hits = {key: [] for key in segments}
    for file in files:
        triangles = trimesh.load_mesh(file,process=False).triangles
        lower, upper = triangles.min(axis=1), triangles.max(axis=1)
        for key,(p,q,radii) in segments.items():
            low, high = np.minimum(p,q)-radii, np.maximum(p,q)+radii
            select = ((upper>=low)&(lower<=high)).all(axis=1)
            if not select.any():
                continue
            t = triangles[select]
            points = np.linspace(p,q,1+max(1,math.ceil(math.dist(p,q)/.04)))
            if any(clip_triangles(t,np.minimum(a,b)-radii,np.maximum(a,b)+radii)
                   for a,b in zip(points,points[1:])):
                hits[key].append(file.name)
    return hits


def survey():
    provenance = CAND/"evidence/direct_f04_cruise3_design_20261202"
    path = provenance/"route_design.json"
    terrain_path = provenance/"height_profile.npz"
    plan = json.loads(path.read_text())
    inputs = {Path(p):v for p,v in plan["survey_assets_sha256"].items()}
    assert all(digest(p)==v for p,v in inputs.items())
    aero = ROOT/"rm27_sim/models/drone_harrier/model.sdf"
    assert aero in inputs and WORLD in inputs
    meshes = [*sorted((ARENA/"meshes").glob("*.stl")), WORLD.parent/"meshes/arena_safety_net.obj"]
    assert set(meshes) <= inputs.keys()
    with np.load(terrain_path) as f:
        profile_extents = {k:list(f[k].shape) for k in f.files}
    start = np.array(json.loads((HISTORY/"flight_audit.json").read_text())["metrics"]["final_truth_enu"])
    nodes = {k:np.asarray(v) for k,v in plan["nodes"].items()}
    hold = np.r_[start[:2],1.60]
    pad = np.array([13.116631,7.032968,1.9558063])
    overhead = np.r_[pad[:2],3.0]
    # Heading-independent inflation for transit plus braking at each corner.
    # At lift, the measured support surface is excluded only below the initial
    # contact interval; any meshes above the start of each swept box still count.
    lift_min = np.r_[start[:2],start[2]+.14]
    pad_near = np.r_[pad[:2],pad[2]+.15]
    lines = dict(
        board_lift=(lift_min,hold,[.19,.19,.08]),
        board_turn=(hold,hold,[.23,.23,.20]),
        leave_board=(hold,nodes["terminal_gate"],[.22,.22,.20]),
        climb_corridor=(nodes["terminal_gate"],nodes["descent_start"],[.22,.22,.20]),
        west_cruise=(nodes["descent_start"],nodes["south_exit"],[.22,.22,.20]),
        south_corridor=(nodes["south_exit"],nodes["south_turn"],[.19,.19,.20]),
        pad_corner=(nodes["south_turn"],nodes["cruise_top"],[.16,.16,.17]),
        pad_top=(nodes["cruise_top"],overhead,[.125,.125,.14]),
        pad_approach=(overhead,pad_near,[.125,.125,.14]),
        forbidden_direct=(np.r_[hold[:2],3.],overhead,[.23,.23,.20]),
        alternative_vertical_to_cruise=(lift_min,np.r_[hold[:2],3.],[.19,.19,.08]))
    higher=np.r_[start[:2],2.60]
    lines.update(board_lift_high=(lift_min,higher,[.23,.23,.12]),
                 board_turn_high=(higher,higher,[.27,.27,.21]),
                 join_west_cruise=(higher,nodes["descent_start"],[.25,.25,.20]))
    lines.update(board_lift_16=(lift_min,hold,[.23,.23,.12]),
                 board_turn_16=(hold,hold,[.26,.26,.21]))
    hits = sweeping_hits(lines, meshes)
    # A West-facing arrival has the optical center 26 mm west of the
    # body; the historical position is the East-facing reference.
    west_target = np.array([13.142631+.026,7.032968,1.9558063])
    west_near=np.r_[west_target[:2],west_target[2]+.15]
    west_hits = sweeping_hits({"west_yaw_final":(np.r_[west_target[:2],3.],west_near,[.125,.125,.14])},
                              meshes)
    # At ground, the board must project entirely inside both frame bounds even
    # for a stationary qualification. Test the measured layout as a diagnostic.
    from f04_board_anchor import BOARD_POINTS, K, LEVER, LEFT_OPTICAL_TO_FLU
    projection=[]
    for lever in LEVER:
        xyz=(BOARD_POINTS-start-lever)@LEFT_OPTICAL_TO_FLU
        pix=xyz[:,:2]/xyz[:,2:3]*K[0,0]+K[:2,2]
        projection.append(dict(in_frame=bool((xyz[:,2]>0).all() and (pix>=[0,0]).all()
                                and (pix<[960,720]).all()),min_px=pix.min(axis=0).tolist(),
                               max_px=pix.max(axis=0).tolist()))
    return dict(scope="offline static geometry only; never used as vehicle feedback",
                source_hashes={str(k):v for k,v in inputs.items()}|
                {str(p):digest(p) for p in (path,terrain_path,Path(__file__).resolve())},
                profile_arrays=profile_extents,segments_enu={k:[p.tolist(),q.tolist(),r] for k,(p,q,r) in lines.items()},
                mesh_hits=hits, west_facing_terminal_check=west_hits, body_target_east_facing_enu=pad.tolist(),
                body_target_west_facing_enu=west_target.tolist(),
                board_on_ground_projection=projection, grade="OFFLINE_ONLY",
                exclusions=["first 0.14 m body-center lift near support surface",
                            "powered flip footprint and actual turn/braking tracking",
                            "last 0.15 m above settled body height; requires qualified Tag/height contact strategy"])
    

if __name__ == "__main__":
    p=argparse.ArgumentParser()
    p.add_argument("output",type=Path)
    a=p.parse_args()
    with a.output.open("x") as f:
        json.dump(survey(),f,indent=2)
        f.write("\n")
