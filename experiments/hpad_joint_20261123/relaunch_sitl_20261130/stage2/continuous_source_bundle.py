"""Archive the actual f04 mission source for a new SITL evidence directory."""
import argparse
import hashlib
import io
from pathlib import Path
import tarfile


def inputs(project):
    cand=Path(__file__).resolve().parents[1]
    stage=cand/"stage2"
    exp=cand.parent
    files=[
        *sorted(cand.glob("*.py")), *sorted(cand.glob("*.sh")), cand/"native_stereo_receiver.inc",
        *sorted(cand.glob("f04*.json")), cand/"stage1_scene.sha256",
        *sorted(stage.glob("continuous*")), stage/"run_continuous_once.sh",
        stage/"acceptance.py", stage/"audit.py", stage/"prepare.py", stage/"survey_return.py",
        stage/"front_handoff_geometry.json", stage/"REPRODUCE.md",
        stage/"audit_dual_tag.py", *sorted((cand/"analysis").glob("*.py")),
        exp/"tag_bootstrap/pose_geometry.py", exp/"start_px4.sh",
        exp/"hangar_front_tag/rm27_hangar_front_tag.sdf",
        project/"env.sh", project/"scripts/truth_recorder.py",
    ]
    return sorted({p for p in files if p.is_file()})


def archive(project,output):
    entries=[]
    with tarfile.open(output,mode="x",format=tarfile.PAX_FORMAT) as f:
        for p in inputs(project):
            name=p.relative_to(project).as_posix()
            content=p.read_bytes()
            spec=tarfile.TarInfo(name)
            spec.size=len(content)
            spec.mode=0o644
            f.addfile(spec,io.BytesIO(content))
            entries.append(f"{hashlib.sha256(content).hexdigest()}  {name}")
        content=("\n".join(entries)+"\n").encode("utf-8")
        spec=tarfile.TarInfo("CONTINUOUS_SOURCE_SHA256SUMS")
        spec.size=len(content)
        spec.mode=0o644
        f.addfile(spec,io.BytesIO(content))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("project",type=Path)
    p.add_argument("output",type=Path)
    args=p.parse_args()
    archive(args.project.resolve(),args.output)
