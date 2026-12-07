"""Build a separate b03-based ORB Viewer library with a VIBA2 observability gate."""
import argparse
from pathlib import Path
import shlex
import subprocess

if __package__:
    from . import continuous_build_orb_local_ba as ba
else:
    import continuous_build_orb_local_ba as ba

HEADER = ba.HERE/"continuous_viba2_observability.hpp"
BRANCH = """                            if (mTinit>mVIBA2Time){
"""
GATE = r'''                                // VIBA1 already aligned gravity. Inspect actual keyframe
                                // rotations before allowing the unconstrained VIBA2 solve.
                                rm27_sitl::Viba2Excitation excitation;
                                auto* map=mpCurrentKeyFrame->GetMap();
                                {
                                    unique_lock<mutex> lock(map->mMutexMapUpdate);
                                    for(auto* kf:map->GetAllKeyFrames())
                                        if(kf && !kf->isBad()) excitation.add(kf->GetImuRotation().cast<double>());
                                }
                                const double ratio=excitation.ratio();
                                std::cout<<"[RM27_VIBA2_EXCITATION] kf="<<mpCurrentKeyFrame->mnId
                                         <<" sim_s="<<mpCurrentKeyFrame->mTimeStamp
                                         <<" keyframes="<<excitation.count()<<" ratio="<<ratio
                                         <<" qualified="<<(ratio>=rm27_sitl::Viba2Excitation::minimum_ratio)
                                         <<std::endl;
                                if(ratio>=rm27_sitl::Viba2Excitation::minimum_ratio) {
'''
END = '''                                } else cout<<"VIBA 2 deferred; initialization conditions not met"<<endl;
'''


def patch(source):
    if source.count(BRANCH)!=1 or source.count(END)!=1 or source.index(BRANCH)>source.index(END):
        raise ValueError("VIBA2 branch changed")
    a=source.index(BRANCH)+len(BRANCH)
    b=source.index(END,a)+len(END)
    return ('#include "continuous_viba2_observability.hpp"\n'+source[:a]+GATE+
            "".join("    "+line for line in source[a:b].splitlines(keepends=True))+
            "                                }\n"+source[b:])


def build(out):
    old=ba.CAND/"build/orb_frame_bias_b03"
    variants=ba.EXP/"kf_motion/debounce_v2"
    source=variants/"LocalMapping.cc"
    flags,link_file=ba.META/"flags.make",ba.META/"link.txt"
    subprocess.run(["sha256sum","--status","-c",str(old/"orb_inputs.sha256")],check=True)
    generated_source=patch(source.read_text())
    out.mkdir(exist_ok=False)
    generated=out/"LocalMapping.cc"
    generated.write_text(generated_source)
    obj=out/"LocalMapping.cc.o"
    args=[arg for l in flags.read_text().splitlines() if l.startswith("CXX_")
          for arg in shlex.split(l.split("=",1)[1])]
    subprocess.run(["/usr/bin/c++",*args,"-I"+str(variants),"-I"+str(ba.HERE),
                    "-c",str(generated),"-o",str(obj)],cwd=ba.BASE,check=True)
    lib=out/"libORB_SLAM3.so"
    mapping={
        "lib/libORB_SLAM3.so":lib,
        "CMakeFiles/ORB_SLAM3.dir/src/Viewer.cc.o":ba.EXP/"viewer_forward_20261127/Viewer.cc.o",
        "CMakeFiles/ORB_SLAM3.dir/src/Tracking.cc.o":ba.EXP/"tracking_handoff/Tracking.cc.o",
        "CMakeFiles/ORB_SLAM3.dir/src/LocalMapping.cc.o":obj,
        "CMakeFiles/ORB_SLAM3.dir/src/Optimizer.cc.o":old/"Optimizer.cc.o",
    }
    link=shlex.split(link_file.read_text())
    if any(link.count(k)!=1 for k in mapping):
        raise ValueError("locked ORB link layout changed")
    cmd=[str(mapping.get(a,a)) for a in link if not a.startswith("-Wl,--dependency-file=")]
    subprocess.run(cmd,cwd=ba.BASE,check=True)
    (out/"frame_bias_mode.txt").write_text("frame\n")
    # Include the b03 manifests' original paths and the particular objects
    # actually linked, not an unverified directory name.
    paths=[old/"orb_inputs.sha256",source,variants.parent/"low_motion.hpp",generated,flags,link_file,
           lib,HEADER,Path(__file__).resolve(),out/"frame_bias_mode.txt"]
    paths.extend(ba.BASE/a for a in cmd if a.endswith((".o",".so")) and (ba.BASE/a).is_file())
    ba.write_manifest(paths,out/"orb_inputs.sha256")


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("build",type=Path)
    build(cli.parse_args().build.resolve())
