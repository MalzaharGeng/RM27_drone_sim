"""Compile the independent replay against the exact frozen SITL SLAM library."""
import argparse
import re
import shlex
from pathlib import Path
import subprocess

from atlas_library_check import ORB, BUILD, LIB, TARGET, HERE


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--target",choices=("net_replay","board_map_probe"),default="net_replay")
    target=ap.parse_args().target
    out = HERE/"build"/target
    out.mkdir(parents=True, exist_ok=True)
    source = HERE/(target+".cc")
    exe, obj, tmp = (out/x for x in (target,target+".o",target+".pending"))
    rules = BUILD/"CMakeFiles"/(TARGET+".dir")
    flags = {}
    for line in (rules/"flags.make").read_text().splitlines():
        m = re.fullmatch(r"(CXX_\w+) = (.*)", line)
        if m:
            flags[m[1]] = shlex.split(m[2])
    with (out/"build.log").open("w") as f:
        subprocess.run(["/usr/bin/c++", *(a for k in ("CXX_DEFINES","CXX_INCLUDES","CXX_FLAGS") for a in flags[k]),
                        "-o", str(obj), "-c", str(source)], cwd=BUILD, stdout=f, stderr=subprocess.STDOUT, check=True)
        link = [a for a in shlex.split((rules/"link.txt").read_text()) if not a.startswith("-Wl,--dependency-file=")]
        link = [str(obj) if a.endswith(f"/{TARGET}.cc.o") else str(LIB) if a == "lib/libORB_SLAM3.so" else a for a in link]
        link[link.index("-o")+1] = str(tmp)
        subprocess.run(link, cwd=BUILD, stdout=f, stderr=subprocess.STDOUT, check=True)
    tmp.replace(exe)
    with (out/"inputs.sha256").open("w") as f:
        subprocess.run(["sha256sum", str(source), str(LIB), str(exe)], stdout=f, check=True)


if __name__ == "__main__":
    main()
