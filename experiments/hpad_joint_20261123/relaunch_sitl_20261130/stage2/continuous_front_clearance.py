"""Offline sweep for the wider, near-H-pad segment used during front Tag recovery."""
import argparse
import json
from pathlib import Path

import numpy as np

from survey_return import ARENA, WORLD, digest, sweeping_hits


def check(reference):
    frozen = json.loads(reference.read_text())
    for name, expected in frozen["source_hashes"].items():
        if digest(Path(name)) != expected:
            raise ValueError("return survey input changed: "+name)
    a,b,_ = frozen["segments_enu"]["west_cruise"]
    a,b = np.array(a),np.array(b)
    start = b+(a-b)*(17.4-b[0])/(a[0]-b[0])
    radii = (.36,.36,.23)
    meshes = [*sorted((ARENA/"meshes").glob("*.stl")),WORLD.parent/"meshes/arena_safety_net.obj"]
    if any(str(m) not in frozen["source_hashes"] for m in meshes):
        raise ValueError("approach sweep includes an unverified mesh")
    hits = sweeping_hits({"front_handoff": (start,b,radii)},meshes)["front_handoff"]
    if hits:
        raise ValueError("front handoff sweep obstructed: "+str(hits))
    return dict(reference_sha256=digest(reference), survey_sha256=digest(Path(__file__)),
                segment="west_cruise", start_enu=start.tolist(), end_enu=b.tolist(),
                swept_radii_m=radii, mesh_hits=hits)


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("reference",type=Path)
    cli.add_argument("output",type=Path)
    args=cli.parse_args()
    result=check(args.reference)
    with args.output.open("x") as handle:
        json.dump(result,handle,indent=2)
        handle.write("\n")
