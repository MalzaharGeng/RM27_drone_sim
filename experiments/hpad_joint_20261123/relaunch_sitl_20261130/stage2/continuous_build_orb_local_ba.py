"""Build the f04 a07 Viewer library with a mature local BA commit gate."""
import argparse
import hashlib
from pathlib import Path
import shlex
import subprocess

HERE = Path(__file__).resolve().parent
CAND = HERE.parent
EXP = CAND.parent
ORB = Path.home() / "ORB_SLAM3"
BASE = ORB / "build"
META = BASE / "CMakeFiles/ORB_SLAM3.dir"
HEADER = HERE / "continuous_orb_local_ba_guard.hpp"

GUARD = r'''
    // ORB propagates the first frame after this update from the newest
    // optimized temporal keyframe instead of the previous tracking frame.
    // Commit a small refinement, or keep the entire prior graph intact.
    // Bootstrap/VIBA1/VIBA2 keep their original optimizer behaviour.
    if (pMap->GetIniertialBA2())
    {
        const auto* anchor = static_cast<const VertexPose*>(optimizer.vertex(pKF->mnId));
        const double correction = (anchor->estimate().twb -
                                   pKF->GetImuPosition().cast<double>()).norm();
        if (!rm27_sitl::accept_mature_local_ba_anchor(correction))
        {
            for (auto* kf : vpOptimizableKFs) kf->mnBALocalForKF = 0;
            for (auto* kf : lpOptVisKFs) kf->mnBALocalForKF = 0;
            for (auto* kf : lFixedKeyFrames) kf->mnBAFixedForKF = 0;
            std::cerr << "[RM27_LOCAL_BA] rejected mature keyframe update"
                      << " kf=" << pKF->mnId << " kf_sim_s=" << pKF->mTimeStamp
                      << " position_correction_m=" << correction << std::endl;
            return;
        }
    }
'''


def patch_optimizer(source):
    start = source.index("void Optimizer::LocalInertialBA(")
    end = source.index("Eigen::MatrixXd Optimizer::Marginalize(", start)
    fn = source[start:end]
    anchor = "    if(!vToErase.empty())\n"
    if fn.count(anchor) != 1 or fn.index(anchor) < fn.index("lock(pMap->mMutexMapUpdate)"):
        raise ValueError("locked LocalInertialBA commit boundary changed")
    return ('#include "continuous_orb_local_ba_guard.hpp"\n' + source[:start] +
            fn.replace(anchor, GUARD + "\n" + anchor) + source[end:])


def write_manifest(paths, destination):
    with destination.open("x") as manifest:
        for path in sorted(set(paths)):
            with path.open("rb") as f:
                sha = hashlib.file_digest(f, "sha256").hexdigest()
            manifest.write(f"{sha}  {path}\n")


def build(out):
    source = ORB / "src/Optimizer.cc"
    flags, link_recipe = META / "flags.make", META / "link.txt"
    baseline = EXP / "viewer_forward_20261127"
    subprocess.run(["sha256sum", "--status", "-c", str(baseline / "sha256sums.txt")], check=True)
    out.mkdir(exist_ok=False)
    patched = out / "Optimizer.cc"
    patched.write_text(patch_optimizer(source.read_text()))
    obj = out / "Optimizer.cc.o"
    flags_args = [arg for line in flags.read_text().splitlines() if line.startswith("CXX_")
                  for arg in shlex.split(line.split("=", 1)[1])]
    subprocess.run(["/usr/bin/c++", *flags_args, "-I" + str(HERE),
                    "-c", str(patched), "-o", str(obj)], cwd=BASE, check=True)
    lib = out / "libORB_SLAM3.so"
    mapping = {
        "lib/libORB_SLAM3.so": lib,
        "CMakeFiles/ORB_SLAM3.dir/src/Viewer.cc.o": baseline / "Viewer.cc.o",
        "CMakeFiles/ORB_SLAM3.dir/src/Tracking.cc.o": EXP / "tracking_handoff/Tracking.cc.o",
        "CMakeFiles/ORB_SLAM3.dir/src/LocalMapping.cc.o": EXP / "kf_motion/debounce_v2/LocalMapping.cc.o",
        "CMakeFiles/ORB_SLAM3.dir/src/Optimizer.cc.o": obj,
    }
    link = shlex.split(link_recipe.read_text())
    if any(link.count(arg) != 1 for arg in mapping):
        raise ValueError("locked ORB Viewer link layout changed")
    cmd = [str(mapping.get(arg, arg)) for arg in link if not arg.startswith("-Wl,--dependency-file=")]
    subprocess.run(cmd, cwd=BASE, check=True)
    objects = [BASE / arg for arg in cmd if arg.endswith((".o", ".so")) and (BASE / arg).is_file()]
    write_manifest([source, flags, link_recipe, patched, lib, HEADER, Path(__file__).resolve(),
                    baseline / "libORB_SLAM3.so", *objects], out / "orb_inputs.sha256")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("library_build", type=Path)
    build(p.parse_args().library_build.resolve())
