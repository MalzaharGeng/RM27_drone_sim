"""Build an isolated f04 ORB candidate with frame-scoped bias covariance and tracing."""
import argparse
from pathlib import Path
import shlex
import subprocess

if __package__:
    from . import continuous_build_orb_local_ba as ba
else:
    import continuous_build_orb_local_ba as ba

BASE, EXP, HERE, META, ORB = ba.BASE, ba.EXP, ba.HERE, ba.META, ba.ORB

HEADER = HERE / "continuous_orb_frame_bias_trace.hpp"
INERTIAL = "    EdgeInertial* ei = new EdgeInertial(pFrame->{member});"
BEFORE = "    int nBad=0;\n"
AFTER = "    // Recover optimized pose, velocity and biases\n"

TRACE_BEFORE = r'''
    auto& rm27_trace=rm27_sitl::turn_bias_trace();
    const bool rm27_observe=rm27_trace.is_open();
    rm27_sitl::VisualResidual rm27_visual_before;
    Eigen::Vector3d rm27_pre_p,rm27_pre_v,rm27_pre_bg,rm27_pre_ba;
    Eigen::Vector3d rm27_anchor_p,rm27_anchor_v,rm27_anchor_bg,rm27_anchor_ba;
    Eigen::Vector3f rm27_dp,rm27_dv,rm27_dr;
    if(rm27_observe)
    {
        rm27_pre_p=VP->estimate().twb;
        rm27_pre_v=VV->estimate();
        rm27_pre_bg=VG->estimate(); rm27_pre_ba=VA->estimate();
        rm27_anchor_p=VPk->estimate().twb;
        rm27_anchor_v=VVk->estimate();
        rm27_anchor_bg=VGk->estimate(); rm27_anchor_ba=VAk->estimate();
        const IMU::Bias bias(rm27_anchor_ba.x(),rm27_anchor_ba.y(),rm27_anchor_ba.z(),
                            rm27_anchor_bg.x(),rm27_anchor_bg.y(),rm27_anchor_bg.z());
        rm27_dp=rm27_motion_interval.GetDeltaPosition(bias);
        rm27_dv=rm27_motion_interval.GetDeltaVelocity(bias);
        rm27_dr=Sophus::SO3f(rm27_motion_interval.GetDeltaRotation(bias)).log();
        rm27_visual_before=rm27_sitl::visual_residual(VP->estimate(),vpEdgesMono,vpEdgesStereo);
    }
'''

TRACE_AFTER = r'''
    if(rm27_observe)
    {
        const auto visual_after=rm27_sitl::visual_residual(VP->estimate(),vpEdgesMono,vpEdgesStereo);
        std::ostringstream rm27_row;
        rm27_row<<std::setprecision(17)<<std::llround(pFrame->mTimeStamp*1e6)<<','<<pFrame->mnId
                  <<",@BRANCH@,"<<@ANCHOR@->mnId<<','<<std::llround(@ANCHOR@->mTimeStamp*1e6)
                  <<','<<rm27_motion_interval.dT<<','<<rm27_bias_interval.dT
                  <<','<<rm27_bias_interval.C(9,9)<<','<<rm27_bias_interval.C(12,12);
        rm27_sitl::trace_vec(rm27_row,rm27_dp); rm27_sitl::trace_vec(rm27_row,rm27_dv);
        rm27_sitl::trace_vec(rm27_row,rm27_dr); rm27_sitl::trace_vec(rm27_row,rm27_anchor_p);
        rm27_sitl::trace_vec(rm27_row,rm27_anchor_v);
        const Eigen::Vector3d gravity(0,0,-IMU::GRAVITY_VALUE);
        rm27_sitl::trace_vec(rm27_row,gravity);
        rm27_sitl::trace_vec(rm27_row,rm27_pre_p); rm27_sitl::trace_vec(rm27_row,rm27_pre_v);
        rm27_sitl::trace_vec(rm27_row,VP->estimate().twb); rm27_sitl::trace_vec(rm27_row,VV->estimate());
        rm27_sitl::trace_vec(rm27_row,rm27_anchor_bg); rm27_sitl::trace_vec(rm27_row,rm27_anchor_ba);
        rm27_sitl::trace_vec(rm27_row,rm27_pre_bg); rm27_sitl::trace_vec(rm27_row,rm27_pre_ba);
        rm27_sitl::trace_vec(rm27_row,VG->estimate()); rm27_sitl::trace_vec(rm27_row,VA->estimate());
        rm27_sitl::trace_residual(rm27_row,rm27_visual_before);
        rm27_sitl::trace_residual(rm27_row,visual_after);
        rm27_row<<'\n';
        rm27_sitl::write_turn_bias_trace(rm27_row.str());
    }
'''


def once(text, old, new):
    if text.count(old) != 1:
        raise ValueError(f"locked f04 optimizer boundary changed: {old!r}")
    return text.replace(old,new,1)


def instrument_branch(text, *, previous_frame, use_legacy_interval=False):
    member = "mpImuPreintegratedFrame" if previous_frame else "mpImuPreintegrated"
    interval = ("*pFrame->mpImuPreintegrated" if previous_frame and use_legacy_interval
                else "rm27_motion_interval")
    text = once(text, INERTIAL.format(member=member),
                f"    auto& rm27_motion_interval=*pFrame->{member};\n"
                f"    const auto& rm27_bias_interval={interval};\n"
                "    EdgeInertial* ei = new EdgeInertial(&rm27_motion_interval);")
    for offset in (9,12):
        text = once(text, f"pFrame->mpImuPreintegrated->C.block<3,3>({offset},{offset}).cast<double>().inverse()",
                    f"rm27_sitl::bias_walk_information<{offset}>(rm27_bias_interval)")
    before = BEFORE if previous_frame else "    int nBad = 0;\n"
    text = once(text, before, TRACE_BEFORE + "\n" + before)
    suffix = TRACE_AFTER.replace("@BRANCH@", "last_frame" if previous_frame else "last_kf")
    return once(text, AFTER, suffix.replace("@ANCHOR@", "pFp" if previous_frame else "pKF") + "\n" + AFTER)


def patch(source, *, legacy):
    kf = source.index("int Optimizer::PoseInertialOptimizationLastKeyFrame(")
    frame = source.index("int Optimizer::PoseInertialOptimizationLastFrame(",kf)
    end = source.index("void Optimizer::OptimizeEssentialGraph4DoF(",frame)
    return ('#include "continuous_orb_frame_bias_trace.hpp"\n' + source[:kf]
            + instrument_branch(source[kf:frame],previous_frame=False)
            + instrument_branch(source[frame:end],previous_frame=True,use_legacy_interval=legacy)
            + source[end:])


def build(out, *, legacy):
    src=ORB/"src/Optimizer.cc"
    baseline=EXP/"viewer_forward_20261127"
    flags, link_recipe=META/"flags.make", META/"link.txt"
    subprocess.run(["sha256sum","--status","-c",str(baseline/"sha256sums.txt")],check=True)
    out.mkdir(exist_ok=False)
    generated=out/"Optimizer.cc"
    generated.write_text(patch(ba.patch_optimizer(src.read_text()),legacy=legacy))
    mode=out/"frame_bias_mode.txt"
    mode.write_text(("legacy" if legacy else "frame") + "\n")
    obj=out/"Optimizer.cc.o"
    compile_flags=[f for line in flags.read_text().splitlines() if line.startswith("CXX_")
                   for f in shlex.split(line.split("=",1)[1])]
    subprocess.run(["/usr/bin/c++",*compile_flags,"-I"+str(HERE),"-c",str(generated),"-o",str(obj)],
                   cwd=BASE,check=True)
    lib=out/"libORB_SLAM3.so"
    mapping={
        "lib/libORB_SLAM3.so":lib,
        "CMakeFiles/ORB_SLAM3.dir/src/Viewer.cc.o":baseline/"Viewer.cc.o",
        "CMakeFiles/ORB_SLAM3.dir/src/Tracking.cc.o":EXP/"tracking_handoff/Tracking.cc.o",
        "CMakeFiles/ORB_SLAM3.dir/src/LocalMapping.cc.o":EXP/"kf_motion/debounce_v2/LocalMapping.cc.o",
        "CMakeFiles/ORB_SLAM3.dir/src/Optimizer.cc.o":obj,
    }
    link=shlex.split(link_recipe.read_text())
    if any(link.count(k)!=1 for k in mapping):
        raise ValueError("locked ORB Viewer link layout changed")
    cmd=[str(mapping.get(arg,arg)) for arg in link if not arg.startswith("-Wl,--dependency-file=")]
    subprocess.run(cmd,cwd=BASE,check=True)
    objects=[BASE/arg for arg in cmd if arg.endswith((".o",".so")) and (BASE/arg).is_file()]
    ba.write_manifest([src,flags,link_recipe,generated,mode,HEADER,ba.HEADER,lib,Path(__file__).resolve(),
                    HERE/"continuous_build_orb_local_ba.py",baseline/"libORB_SLAM3.so",*objects],
                   out/"orb_inputs.sha256")


if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("library_build",type=Path)
    p.add_argument("--legacy-bias-interval",action="store_true",help="instrument the old covariance for A/B comparison")
    args=p.parse_args()
    build(args.library_build.resolve(),legacy=args.legacy_bias_interval)
