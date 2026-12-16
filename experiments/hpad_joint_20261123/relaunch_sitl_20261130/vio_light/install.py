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
NODE_SHA = "4b6f9f7572dd9a90aeca450c02bc01df67f874a2de81c5b611aa9e7726ee5e42"
RECORDER_SHA = "b270fcecf8e542948539fb36df5e3a0c1430b093e4ef9ba2e11bda8ddd05d950"

def digest(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()

def patch(src, dest, diff, sha=None):
    if sha is not None and digest(src) != sha:
        raise ValueError(f"frozen source changed: {src}")
    shutil.copy2(src, dest)
    subprocess.run(["patch", "--batch", "--forward", "--fuzz=0",
                    str(dest), str(diff)], check=True)

def build(runtime, dest, orb):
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
    old_obj = cc[cc.index("-o") + 1]
    for flag, value in (("-MT", obj), ("-MF", obj.with_suffix(".o.d")), ("-o", obj), ("-c", src)):
        cc[cc.index(flag) + 1] = str(value)
    compiler = 2 if Path(cc[0]).name == "ccache" else 1
    cc[compiler:compiler] = ["-I" + str(path) for path in (a07, orig.parent)]
    subprocess.run(cc, cwd=ninja, check=True)
    link = shlex.split(next(line for line in lines if f" -o {NODE} " in line).split(" && ")[1])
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
    stereo = out / "stereo_slam_node"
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
             *sorted((snapshot / "patches").glob("*.patch")))
    (out / "inputs.sha256").write_text("".join(f"{digest(p)}  {p}\n" for p in parts))

def install(runtime, dest, orb):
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
    for folder in ("build", "evidence"):
        to = dest / folder
        to.mkdir()
        for p in (runtime / folder).iterdir():
            if folder == "build" and p.name == "direct_vio_a09":
                continue
            (to / p.name).symlink_to(p.resolve(), target_is_directory=p.is_dir())
    build(runtime, dest, orb)
    (dest / ".rm27-vio-light").write_text("a09 / b04\n")
    print(f"a09 ready: {dest}")

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runtime", type=Path, help="frozen relaunch_sitl_20261130 runtime")
    parser.add_argument("output", type=Path, help="new sibling directory")
    parser.add_argument("--orb", type=Path, default=Path.home() / "ORB_SLAM3")
    a = parser.parse_args()
    try:
        install(a.runtime.resolve(strict=True), a.output.absolute(), a.orb.resolve(strict=True))
    except (ValueError, OSError, subprocess.CalledProcessError) as e:
        parser.exit(1, f"install failed: {e}\n")

if __name__ == "__main__":
    main()
