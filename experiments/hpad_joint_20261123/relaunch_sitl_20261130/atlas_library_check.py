"""Run the ORB save/readback fixture against the frozen SITL shared library."""
import argparse
from pathlib import Path
import hashlib
import os
import re
import shlex
import subprocess


HERE = Path(__file__).resolve().parent
ORB = Path.home()/"ORB_SLAM3"
BUILD = ORB/"build"
LIB = HERE.parent/"viewer_forward_20261127/libORB_SLAM3.so"
TARGET = "stereo_inertial_save_replay"


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("run", nargs="?", default="atlas_library_a02")
    ap.add_argument("--cold-from", type=Path)
    ap.add_argument("--geometric", action="store_true", help="try standalone fresh-image pose against the loaded old map")
    args = ap.parse_args()
    if not re.fullmatch(r"[a-z0-9_]+", args.run):
        ap.error("use a new simple run ID")
    out = HERE/"evidence"/args.run
    out.mkdir(parents=True, exist_ok=False)
    source = ORB/"tests"/(TARGET+".cc")
    text = source.read_text()
    old = "nav.referenceEpoch>0 && nav.referenceEpoch>=lastNavigationEpoch"
    assert text.count(old) == 1
    # This frozen SITL library starts a valid reference at epoch zero. Keep
    # the actual monotonicity, tracking and map readback assertions unchanged.
    src = out/source.name
    text = text.replace(old, "nav.referenceEpoch>=lastNavigationEpoch")
    if args.cold_from:
        archive = args.cold_from.resolve(strict=True)
        if not archive.is_file() or archive.suffix != ".osa":
            ap.error("provide a fixture Atlas archive")
        (out/"cold_map.osa").symlink_to(archive)
        marker = "    System slam(argv[1],settings.string(),System::IMU_STEREO,false);"
        assert text.count(marker) == 1
        text = text.replace(marker, r'''    std::ofstream(settings, std::ios::app) << "System.LoadAtlasFromFile: \"cold_map\"\n";
    System slam(argv[1],settings.string(),System::IMU_STEREO,false);
    slam.ActivateLocalizationMode();
    size_t oldMap = 0, newMap = 0, fusionReady = 0;
    int coldImuIndex = 0;
    for (int i=0; i<180; ++i) {
        const double t=i/30.0;
        std::vector<IMU::Point> imu;
        while (coldImuIndex/200.0<=t) {
            const double ti=coldImuIndex/200.0;
            const auto R=orientation(ti);
            const Eigen::Vector3f a=R.inverse()*(acceleration(ti)-Eigen::Vector3f(0,9.81f,0));
            const Eigen::Vector3f w=(orientation(ti-0.0001).inverse()*orientation(ti+0.0001)).log()/0.0002f;
            imu.emplace_back(a.x(),a.y(),a.z(),w.x(),w.y(),w.z(),ti+1.0);
            ++coldImuIndex;
        }
        slam.TrackStereo(render(planes,t,false),render(planes,t,true),t+1.0,imu);
        const auto nav=slam.GetNavigationState();
        if(nav.valid) {
            if(nav.mapId==0) ++oldMap;
            else ++newMap;
            if(nav.inertialBA2 && nav.velocityValid) ++fusionReady;
        }
    }
    std::cout<<"COLD_ATLAS_RESULT old_map_frames="<<oldMap<<" new_map_frames="<<newMap
             <<" inertial_navigation_ready_frames="<<fusionReady<<std::endl;
    slam.Shutdown();
    return oldMap && fusionReady ? 0 : 3;
''')
    if args.geometric:
        if not args.cold_from:
            ap.error("--geometric requires --cold-from")
        text = text.replace("using namespace ORB_SLAM3;", """using namespace ORB_SLAM3;
namespace ORB_SLAM3 {
struct FlightMapRegression {
    static int locate(System& s,const cv::Mat& l,const cv::Mat& r,double t, Map* map,
                      Eigen::Vector3f& p) {
        auto& track=*s.mpTracker;
        if(track.mpCamera2)throw std::runtime_error("expect rectified fixture");
        std::unique_lock<std::mutex> lock(map->mMutexMapUpdate);
        track.mCurrentFrame=Frame(l,r,t,track.mpORBextractorLeft, track.mpORBextractorRight,
            track.mpORBVocabulary,track.mK,track.mDistCoef,track.mbf,track.mThDepth,track.mpCamera,
            nullptr,*track.mpImuCalib);
        if(!track.Relocalization(map))return 0;
        const auto& f=track.mCurrentFrame;
        int inliers=0;
        for(int i=0; i<f.N;++i) {
            if(f.mvpMapPoints[i] && !f.mvbOutlier[i])++inliers;
        }
        p=track.mCurrentFrame.GetImuPose().translation();
        return inliers;
    }
    static Map* exact_saved_map(System& s) {
        for(auto* m:s.mpAtlas->GetAllMaps())
            if(m->GetId()==0 && m->isImuInitialized() && m->GetIniertialBA2() && !m->IsBad())return m;
        return nullptr;
    }
};
}
""", 1)
        a=text.index("    slam.ActivateLocalizationMode();")
        b=text.index("\n    int saves=0",a)
        text=text[:a]+r"""    auto* map=FlightMapRegression::exact_saved_map(slam);
    require(map!=nullptr,"expected old map id=0, mature and loaded");
    size_t succeeded=0;
    for (int i=0; i<16; ++i) {
        const double t=1.0+i*.2;
        Eigen::Vector3f pose=Eigen::Vector3f::Zero();
        const int n=FlightMapRegression::locate(slam,render(planes,t,false),render(planes,t,true),t+100.,map,pose);
        if(n>=50 && pose.allFinite())++succeeded;
        std::cout<<"COLD_GEOMETRY frame="<<i<<" inliers="<<n<<" p="<<pose.transpose()<<std::endl;
    }
    std::cout<<"COLD_GEOMETRY_RESULT matches="<<succeeded<<"/16 map="<<map->GetId()<<std::endl;
    slam.Shutdown();
    return succeeded>=12?0:3;
"""+text[b:]
    src.write_text(text)
    rules = BUILD/"CMakeFiles"/(TARGET+".dir")
    flags = {}
    for line in (rules/"flags.make").read_text().splitlines():
        m = re.fullmatch(r"(CXX_\w+) = (.*)", line)
        if m:
            flags[m[1]] = shlex.split(m[2])
    obj = out/"fixture.o"
    exe = out/TARGET
    log = out/"build.log"
    with log.open("w") as f:
        subprocess.run(["/usr/bin/c++", *(a for k in ("CXX_DEFINES","CXX_INCLUDES","CXX_FLAGS") for a in flags[k]),
                        "-o", str(obj), "-c", str(src)], cwd=BUILD, stdout=f, stderr=subprocess.STDOUT, check=True)
        link = [a for a in shlex.split((rules/"link.txt").read_text()) if not a.startswith("-Wl,--dependency-file=")]
        link = [str(obj) if a.endswith(f"/{TARGET}.cc.o") else str(LIB) if a == "lib/libORB_SLAM3.so" else a for a in link]
        link[link.index("-o")+1] = str(exe)
        subprocess.run(link, cwd=BUILD, stdout=f, stderr=subprocess.STDOUT, check=True)
    with (out/"inputs.sha256").open("w") as f:
        for p in (source, src, LIB, exe):
            with p.open("rb") as data:
                f.write(f"{hashlib.file_digest(data, 'sha256').hexdigest()}  {p}\n")
    with (out/"replay.log").open("w") as f:
        return subprocess.run([str(exe),str(ORB/"Vocabulary/ORBvoc.txt"),str(out)],
                              cwd=out, env=os.environ | {"LD_PRELOAD":str(LIB)},
                              stdout=f, stderr=subprocess.STDOUT, timeout=120).returncode


if __name__ == "__main__":
    raise SystemExit(main())
