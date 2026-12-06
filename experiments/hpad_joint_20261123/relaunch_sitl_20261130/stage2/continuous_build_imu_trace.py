"""Build a no-arm diagnostic PX4 from the frozen RM27 NED candidate units."""

import argparse
import hashlib
from pathlib import Path
import shlex
import shutil
import subprocess
import sys

CAND = Path(__file__).resolve().parents[1]
PX4 = CAND.parents[2]/"PX4-Autopilot"
BASE = PX4/"build/px4_sitl_default"
FROZEN = CAND.parent/"height20/px4_ned"
TRACE = r'''
static bool rm27_imu_trace(const gz::msgs::IMU &msg, uint64_t now)
{
    static FILE *out = []()->FILE * {
        const char *path = std::getenv("RM27_PX4_IMU_TRACE");
        FILE *f = path ? std::fopen(path, "wx") : nullptr;
        if(f) {
            std::setvbuf(f, nullptr, _IOLBF, 0);
            std::fputs("source_sim_us,px4_callback_us,host_mono_us,az,forwarded\n", f);
        }
        return f;
    }();
    if (!out || !msg.header().has_stamp()) { return true; }
    const auto &t = msg.header().stamp();
    const auto mono = std::chrono::steady_clock::now().time_since_epoch();
    const auto source = t.sec()*1000000LL+t.nsec()/1000;
    static const long long drop_at = [] {
        const char *value = std::getenv("RM27_DIAGNOSTIC_IMU_DROP_AT_US");
        return value ? std::strtoll(value, nullptr, 10) : 0LL;
    }();
    const bool forwarded = !(drop_at > 0 && source >= drop_at && source < drop_at + 320000);
    std::fprintf(out,"%lld,%llu,%lld,%.6f,%d\n",
        static_cast<long long>(source),
        static_cast<unsigned long long>(now),
        static_cast<long long>(std::chrono::duration_cast<std::chrono::microseconds>(mono).count()),
        msg.linear_acceleration().z(), int(forwarded));
    return forwarded;
}
'''


def write_guarded_imu(original, target):
    source=original.read_text()
    for name in ("accel","gyro"):
        previous="_"+name+"_timestamp_sample_last"
        current=name+".timestamp_sample"
        interval=f"if ({current} > {previous})"
        dt=f"const float dt = ({current} - {previous}) * 1e-6f;"
        if source.count(interval)!=1 or source.count(dt)!=1:
            raise ValueError("upstream sample-time source changed")
        source=source.replace(interval,
            f"if (rm27_sitl::imu_interval_valid({previous},{current}))",1)
        # The old error branch was also used for missing samples; a forward
        # discontinuity is skipped, while backwards time still logs an error.
        old=f'}} else {{\n\t\t\t\tPX4_ERR("%d - {name} '
        new=f'}} else if ({previous} != 0 && {current} <= {previous}) {{\n\t\t\t\tPX4_ERR("%d - {name} '
        if source.count(old)!=1:
            raise ValueError("upstream IMU diagnostic changed")
        source=source.replace(old,new,1).replace(dt,
            f"const float dt = rm27_sitl::imu_interval_valid({previous},{current})"
            f" ? ({current} - {previous}) * 1e-6f : 0.f;",1)
    target.write_text('#include "continuous_imu_gap_guard.hpp"\n'+source)


def main(out, *, guard, diagnostic):
    out.mkdir()
    gz=PX4/"src/modules/simulation/gz_bridge/GZBridge.cpp"
    imu=PX4/"src/modules/sensors/vehicle_imu/VehicleIMU.cpp"
    snapshot=FROZEN/"GZBridge.cpp"
    header=Path(__file__).with_name("continuous_imu_gap_guard.hpp")
    lines=subprocess.check_output(["ninja","-C",str(BASE),"-t","commands","bin/px4"],text=True).splitlines()
    libs={p.name:p for p in FROZEN.glob("*.a")}
    additional=[]
    if diagnostic:
        source=out/gz.name
        text=snapshot.read_text()
        hook='void GZBridge::imuCallback(const gz::msgs::IMU &msg)\n{\n\tconst uint64_t timestamp = hrt_absolute_time();'
        if text.count(hook)!=1:
            raise ValueError("frozen IMU callback changed")
        source.write_text('#include <chrono>\n#include <cstdio>\n#include <cstdlib>\n'+text.replace(
            hook,TRACE+hook+'\n\tif (!rm27_imu_trace(msg,timestamp)) { return; }'))
        additional.append((gz,source,FROZEN/"libmodules__simulation__gz_bridge.a"))
    if guard:
        source=out/imu.name
        write_guarded_imu(imu,source)
        additional.append((imu,source,BASE/"src/modules/sensors/vehicle_imu/libvehicle_imu.a"))
    files=[Path(__file__).resolve(),snapshot,FROZEN/"px4",*sorted(libs.values())]
    if guard:
        files.append(header)
    for original,source,archive in additional:
        cc=shlex.split(next(line for line in lines if " -c "+str(original) in line))
        dest=out/(source.name+".o")
        for opt,new in (("-MT",dest),("-MF",dest.with_suffix(".o.d")),("-o",dest),("-c",source)):
            cc[cc.index(opt)+1]=str(new)
        cc[2:2]=["-I"+str(original.parent),"-I"+str(header.parent)]
        subprocess.run(cc,cwd=BASE,check=True)
        lib=out/archive.name
        shutil.copy2(archive,lib)
        subprocess.run(["ar","r",str(lib),str(dest)],check=True)
        libs[lib.name]=lib
        files.extend((original,source,archive,lib))
    link=shlex.split(next(line for line in lines if " -o bin/px4 " in line).split(" && ")[1])
    link=[str(libs[Path(x).name]) if Path(x).name in libs else x for x in link if not x.startswith("-Wl,--dependency-file=")]
    link[link.index("-o")+1]=str(out/"px4")
    subprocess.run(link,cwd=BASE,check=True)
    for path in FROZEN.glob("px4-*"):
        if path.is_symlink():
            (out/path.name).symlink_to("px4")
        elif path.is_file():
            shutil.copy2(path,out/path.name)
    files.extend((out/"px4",out/"px4-alias.sh"))
    with (out/"inputs.sha256").open("x") as manifest:
        for path in dict.fromkeys(files):
            with path.open("rb") as f:
                manifest.write(f"{hashlib.file_digest(f,'sha256').hexdigest()}  {path}\n")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    parser.add_argument("--gap-guard",action="store_true")
    parser.add_argument("--production",action="store_true",help="no trace callback or injection hook")
    args=parser.parse_args()
    if args.production and not args.gap_guard:
        parser.error("--production requires --gap-guard")
    main(args.output.resolve(),guard=args.gap_guard,diagnostic=not args.production)
