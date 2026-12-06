"""Build an isolated Harrier flip candidate that flags gravity-changing resets."""
from pathlib import Path
import hashlib
import shlex
import shutil
import subprocess

HERE=Path(__file__).resolve().parent
PRE=Path.home()/"px4_flip_recovery_20261120"
VERIFIED=PRE/"harrier_closed_20261122"
ORIGINAL=PRE/"buildrepo"
BUILD=ORIGINAL/"build/px4_sitl_default"
OUT=HERE/"build/harrier_board_yaw_reset"
BASE_SHA="1a646ccf02875a2272e4ebaa053b9b7f2f7616c50a06480aaae3ac1b90325ba1"


def sha(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f,"sha256").hexdigest()


def main():
    old_bin=VERIFIED/"build/px4_sitl_default/bin/px4"
    if sha(old_bin)!=BASE_SHA:
        raise ValueError("verified Harrier baseline binary changed")
    OUT.mkdir(parents=True,exist_ok=False)
    out=OUT/"build/px4_sitl_default"
    private_bin=out/"bin"
    private_bin.mkdir(parents=True)
    for name in ("etc","rootfs"):
        (out/name).symlink_to(VERIFIED/"build/px4_sitl_default"/name,target_is_directory=True)
    for name in ("Tools","test_data"):
        (OUT/name).symlink_to(VERIFIED/name,target_is_directory=True)
    for old in old_bin.parent.glob("px4-*"):
        if old.is_symlink() and old.resolve()==old_bin.resolve():
            (private_bin/old.name).symlink_to("px4")
        else:
            shutil.copy2(old,private_bin/old.name)
    source=VERIFIED/"sources/FlipRecovery.cpp"
    src=OUT/source.name
    code=source.read_text()
    marker="\t\tif (PX4_ISFINITE(norm_sq) && norm_sq >= .99f && norm_sq <= 1.01f &&\n\t\t    vector_sq <= norm_sq * sin_half_degree_sq) {"
    assert code.count(marker)==1
    code=code.replace(marker,'''        // The Harrier servo acts on row 2 of R_body_to_NED and body gyro.
        // A world-yaw-only frame reset leaves both inputs invariant. Keep the
        // same one-degree bound on gravity direction; retain full-angle
        // checks for every other policy. The candidate is isolated to SITL.
        const char* experimental = getenv("PX4_HARRIER_YAW_RESET_CANDIDATE");
        const bool gravity_only = experimental && strcmp(experimental,"1")==0 &&
            _harrier_servo_session && _safe;
        const float gravity_sq = delta[1]*delta[1] + delta[2]*delta[2];
        const bool yaw_only = gravity_only && gravity_sq <= norm_sq*sin_half_degree_sq;
        if (PX4_ISFINITE(norm_sq) && norm_sq >= .99f && norm_sq <= 1.01f &&
            (vector_sq <= norm_sq*sin_half_degree_sq || yaw_only)) {
            if (yaw_only && vector_sq > norm_sq*sin_half_degree_sq) {
                PX4_INFO("Harrier SITL: world yaw reset kept gravity direction");
            }''')
    src.write_text(code)
    commands=subprocess.check_output(["ninja","-C",str(BUILD),"-t","commands","bin/px4"],text=True).splitlines()
    old_src=ORIGINAL/"src/modules/flip_recovery/FlipRecovery.cpp"
    cc=shlex.split(next(c for c in commands if f" -c {old_src}" in c))
    obj=OUT/"FlipRecovery.cpp.o"
    cc.insert(next(i+1 for i,a in enumerate(cc) if a.endswith("/c++")), f"-I{source.parent}")
    for flag,value in (("-MT",obj),("-MF",obj.with_suffix(".o.d")),("-o",obj),("-c",src)):
        cc[cc.index(flag)+1]=str(value)
    subprocess.run(cc,cwd=BUILD,check=True)
    archive=OUT/"libmodules__flip_recovery.a"
    shutil.copyfile(VERIFIED/"sources"/archive.name,archive)
    subprocess.run(["ar","rcs",str(archive),str(obj)],check=True)
    link_line=next(c for c in commands if " -o bin/px4 " in c)
    link=shlex.split(next(c for c in link_line.split(" && ") if " -o bin/px4 " in c))
    replacements={"libmodules__flip_recovery.a":archive,
                  "libmodules__simulation__gz_bridge.a":VERIFIED/"sources/libmodules__simulation__gz_bridge.a"}
    assert all(sum(Path(x).name==k for x in link)==1 for k in replacements)
    link=[str(replacements[Path(x).name]) if Path(x).name in replacements else x for x in link if not x.startswith("-Wl,--dependency-file=")]
    result=private_bin/"px4"
    link[link.index("-o")+1]=str(result)
    subprocess.run(link,cwd=BUILD,check=True)
    with (OUT/"candidate.sha256").open("w") as f:
        for path in (old_bin,source,src,archive,*[v for v in replacements.values() if v!=archive],result):
            f.write(f"{sha(path)}  {path}\n")


if __name__=="__main__":
    main()
