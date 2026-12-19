#!/usr/bin/env python3
"""Build a09 and prepare a separate f04 SITL tree from the frozen runtime."""
import argparse
import hashlib
from pathlib import Path
import shlex
import shutil
import subprocess

HERE = Path(__file__).resolve().parent
F04 = HERE.parent
PATCHES = HERE / "patches"
SHELL_FILES = ("direct_vio_entry.sh", "stage2/continuous_launch.sh",
               "stage2/continuous_sitl.sh", "stage2/run_continuous_once.sh")
NODE = "stereo_inertial_sim_node"
BOOTSTRAP_NODE = "stereo_slam_node"
BOOTSTRAP_NODE_SHA = "8101163bb78d5628a5c5b974b26fe8e393c97f9b6595f7a5faf12c43df25fa5e"
FROZEN_PARAMS = HERE / "sitl_v2.3.0_parameters.bson"
FROZEN_PARAMS_SHA = "47050415db1d6b13a4e8e30ba4e2329952a162491b56616864803053b25ace06"
NODE_SHA = "4b6f9f7572dd9a90aeca450c02bc01df67f874a2de81c5b611aa9e7726ee5e42"
RECORDER_SHA = "b270fcecf8e542948539fb36df5e3a0c1430b093e4ef9ba2e11bda8ddd05d950"

def digest(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()

def patch(src, dest, diff, sha=None):
    if sha is not None and digest(src) != sha:
        raise ValueError(f"frozen source changed: {src}")
    shutil.copy2(src, dest)
    apply_patch(dest, diff)

def apply_patch(dest, diff):
    subprocess.run(["patch", "--batch", "--forward", "--fuzz=0",
                    str(dest), str(diff)], check=True)

def build_bootstrap_stereo(a07, fresh, out, ninja, vio_cc, vio_link):
    """Build the auxiliary node with the native Gazebo adapter's dependencies."""
    target = BOOTSTRAP_NODE
    orig = fresh / "node_src/src" / (target + ".cpp")
    src = out / orig.name
    patch(a07 / orig.name, src, PATCHES / "bootstrap_node.patch", BOOTSTRAP_NODE_SHA)
    lines = subprocess.check_output(["ninja", "-C", str(ninja), "-t", "commands", target],
                                    text=True).splitlines()
    cmd = shlex.split(next(line for line in lines if line.endswith(" -c " + str(orig))))
    obj = out / (orig.name + ".o")
    previous = cmd[cmd.index("-o") + 1]
    for flag, value in (("-MT", obj), ("-MF", obj.with_suffix(".o.d")), ("-o", obj), ("-c", src)):
        cmd[cmd.index(flag) + 1] = str(value)
    include_dirs = [vio_cc[i+1] for i, arg in enumerate(vio_cc[:-1])
                    if arg == "-isystem" and "/opt/gz_" in vio_cc[i+1]]
    if not include_dirs:
        raise ValueError("native Gazebo include directories missing from the a07 build")
    compiler = 2 if Path(cmd[0]).name == "ccache" else 1
    cmd[compiler:compiler] = [arg for path in include_dirs for arg in ("-isystem", path)]
    subprocess.run(cmd, cwd=ninja, check=True)
    link = shlex.split(next(line for line in lines if f" -o {target} " in line).split(" && ")[1])
    link[link.index(previous)] = str(obj)
    link[link.index("-o") + 1] = str(out / target)
    link.extend(arg for arg in vio_link if "/opt/gz_" in arg and
                (".so" in arg or arg.startswith("-Wl,-rpath")))
    link.extend(arg for arg in vio_link if "libprotobuf.so" in arg or "libabsl" in arg)
    subprocess.run(link, cwd=ninja, check=True)
    return src, obj

def build(runtime, dest, orb, release_v2_3_0=False):
    a07 = runtime / "build/direct_vio_a07"
    fresh = runtime.parent / "viewer_fresh_20261126"
    ninja = fresh / "node_build"
    orig = fresh / "node_src/src" / (NODE + ".cpp")
    archive = orb / "build/liborbslam3_px4_core.a"
    out = dest / "build/direct_vio_a09"
    out.mkdir()
    src = out / orig.name
    patch(orig, src, PATCHES / "node.patch", NODE_SHA)
    lines = subprocess.check_output(["ninja", "-C", str(ninja), "-t", "commands", NODE],
                                    text=True).splitlines()
    cc = shlex.split(next(line for line in lines if line.endswith(" -c " + str(orig))))
    obj = out / (orig.name + ".o")
    vio_cc = cc.copy()
    old_obj = cc[cc.index("-o") + 1]
    for flag, value in (("-MT", obj), ("-MF", obj.with_suffix(".o.d")), ("-o", obj), ("-c", src)):
        cc[cc.index(flag) + 1] = str(value)
    compiler = 2 if Path(cc[0]).name == "ccache" else 1
    cc[compiler:compiler] = ["-I" + str(path) for path in (a07, orig.parent)]
    subprocess.run(cc, cwd=ninja, check=True)
    link = shlex.split(next(line for line in lines if f" -o {NODE} " in line).split(" && ")[1])
    vio_link = link.copy()
    link[link.index(old_obj)] = str(obj)
    link[link.index(next(x for x in link if x.endswith("/Px4Bridge.cc.o")))] = str(a07 / "Px4Bridge.cc.o")
    link[link.index(str(archive))] = str(a07 / "Px4Vio.o")
    link[link.index("-o") + 1] = str(out / NODE)
    subprocess.run(link, cwd=ninja, check=True)

    original = orb / "src/InputRecording.cc"
    rec = out / original.name
    patch(original, rec, PATCHES / "recorder.patch", RECORDER_SHA)
    flags_path = orb / "build/CMakeFiles/ORB_SLAM3.dir/flags.make"
    flags = [arg for line in flags_path.read_text().splitlines() if line.startswith("CXX_")
             for arg in shlex.split(line.split("=", 1)[1])]
    cv = shlex.split(subprocess.check_output(["pkg-config", "--libs", "opencv4"], text=True))
    library = out / "librecording_worker.so"
    subprocess.run(["c++", *flags, "-shared", "-Wl,-z,defs", "-pthread",
                    str(rec), "-o", str(library), *cv], check=True)
    stereo = out / BOOTSTRAP_NODE
    release_inputs = ()
    if release_v2_3_0:
        release_inputs = (*build_bootstrap_stereo(a07, fresh, out, ninja, vio_cc, vio_link),
                          *sorted((dest / "stage2/bootstrap_params").glob("*.bson")),
                          dest / "stage2/continuous_px4_frozen_start.sh",
                          dest / "stage2/continuous.py", dest / "stage2/continuous_sitl.sh")
    else:
        stereo.symlink_to(a07 / stereo.name)
    native = out / "native_stereo"
    native.touch()
    snapshot = out / "build_sources"
    snapshot.mkdir()
    shutil.copy2(__file__, snapshot / "install.py")
    shutil.copytree(PATCHES, snapshot / "patches")
    parts = (snapshot / "install.py", a07 / "inputs.sha256", orig, src, obj, out / NODE,
             a07 / "Px4Bridge.cc.o", a07 / "Px4Vio.o", stereo, native, flags_path,
             original, orb / "include/InputRecording.h", rec, library,
             *sorted((snapshot / "patches").glob("*.patch")), *release_inputs)
    (out / "inputs.sha256").write_text("".join(f"{digest(p)}  {p}\n" for p in parts))

def install_release_profile(runtime, dest):
    stage2 = dest / "stage2"
    apply_patch(stage2 / "continuous.py", PATCHES / "bootstrap_controller.patch")
    apply_patch(stage2 / "continuous_sitl.sh", PATCHES / "bootstrap_launcher.patch")
    px4_start = stage2 / "continuous_px4_frozen_start.sh"
    patch(runtime.parent / "start_px4.sh", px4_start, PATCHES / "bootstrap_px4_start.patch",
          "c53fe57c9616d6bd1bd604642cbeac99b318b796b67c4a51c1a41f4b4905a48d")
    snap = stage2 / "bootstrap_params"
    snap.mkdir()
    if digest(FROZEN_PARAMS) != FROZEN_PARAMS_SHA:
        raise ValueError("v2.3.0 SITL parameter snapshot changed")
    for name in ("parameters.bson", "parameters_backup.bson"):
        shutil.copy2(FROZEN_PARAMS, snap / name)
    for file in (stage2 / "continuous_sitl.sh", px4_start):
        subprocess.run(["bash", "-n", str(file)], check=True)

def install(runtime, dest, orb, release_v2_3_0=False):
    if runtime.name != "relaunch_sitl_20261130" or dest.parent != runtime.parent:
        raise ValueError("RUNTIME must be the original relaunch_sitl_20261130; OUTPUT must be its sibling")
    if dest.exists() or dest.is_symlink():
        raise ValueError(f"output already exists: {dest}")
    for manifest in ("direct_vio_a07/inputs.sha256", "orb_viba2_excitation_b04/orb_inputs.sha256"):
        subprocess.run(["sha256sum", "--status", "-c", str(runtime / "build" / manifest)], check=True)
    required = ("direct_f04_candidate_05", "direct_f04_outbound_20261202_opt01",
                "direct_f04_stage2_review_20261203", "arena_texture_tuned_f04")
    if not all((runtime / "evidence" / name).is_dir() for name in required):
        raise ValueError("prepare f04 frozen evidence and scene assets first")
    dest.mkdir()
    print(f"Preparing {dest}", flush=True)
    for p in runtime.iterdir():
        if p.is_file() and not p.name.startswith("."):
            shutil.copy2(p, dest / p.name)
    for p in F04.iterdir():
        if p.is_file() and p.suffix in (".py", ".sh", ".json", ".sha256"):
            shutil.copy2(p, dest / p.name)
    shutil.copytree(F04 / "stage2", dest / "stage2", ignore=shutil.ignore_patterns("__pycache__"))
    shutil.copytree(F04 / "analysis", dest / "analysis", ignore=shutil.ignore_patterns("__pycache__"))
    for name in SHELL_FILES:
        patch(F04 / name, dest / name, PATCHES / (Path(name).stem + ".patch"))
        subprocess.run(["bash", "-n", str(dest / name)], check=True)
    if release_v2_3_0:
        install_release_profile(runtime, dest)
    for folder in ("build", "evidence"):
        to = dest / folder
        to.mkdir()
        for p in (runtime / folder).iterdir():
            if folder == "build" and p.name == "direct_vio_a09":
                continue
            (to / p.name).symlink_to(p.resolve(), target_is_directory=p.is_dir())
    build(runtime, dest, orb, release_v2_3_0)
    (dest / ".rm27-vio-light").write_text("a09 / b04\n")
    if release_v2_3_0:
        (dest / ".rm27-sitl-version").write_text("v2.3.0\n")
    print(f"a09 ready: {dest}")

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runtime", type=Path, help="frozen relaunch_sitl_20261130 runtime")
    parser.add_argument("output", type=Path, help="new sibling directory")
    parser.add_argument("--orb", type=Path, default=Path.home() / "ORB_SLAM3")
    parser.add_argument("--release-v2-3-0", action="store_true",
                        help="build the v2.3.0 auxiliary stereo and use its frozen SITL PX4 snapshot")
    a = parser.parse_args()
    try:
        install(a.runtime.resolve(strict=True), a.output.absolute(), a.orb.resolve(strict=True),
                a.release_v2_3_0)
    except (ValueError, OSError, subprocess.CalledProcessError) as e:
        parser.exit(1, f"install failed: {e}\n")

if __name__ == "__main__":
    main()
