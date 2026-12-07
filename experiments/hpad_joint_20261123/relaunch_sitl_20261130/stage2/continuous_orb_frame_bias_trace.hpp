#pragma once

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <limits>
#include <mutex>
#include <sstream>

namespace rm27_sitl {
// Use exactly the covariances of the interval between the two edge endpoints.
template<int Offset, class Interval>
auto bias_walk_information(const Interval& interval) {
    static_assert(Offset == 9 || Offset == 12, "not an IMU bias block");
    return interval.C.template block<3,3>(Offset,Offset).template cast<double>().inverse().eval();
}

struct VisualResidual {
    unsigned finite=0, unusable=0, inliers=0;
    double sum_px2=0, sum_chi2=0;
    template<class Edge,class Projection>
    void add(const Edge& e, const Projection& projected, bool inlier) {
        const auto err=(e.measurement()-projected).eval();
        if(!err.allFinite()) { ++unusable; return; }
        ++finite;
        inliers += inlier;
        sum_px2 += err.squaredNorm();
        sum_chi2 += err.dot(e.information()*err);
    }
    double rms() const {
        return finite ? std::sqrt(sum_px2/finite) : std::numeric_limits<double>::quiet_NaN();
    }
};

template<class Pose,class MonoEdges,class StereoEdges>
VisualResidual visual_residual(const Pose& pose, const MonoEdges& mono, const StereoEdges& stereo) {
    VisualResidual result;
    // Project the same observations at both poses without changing g2o
    // edges, frame outliers, map points or optimizer state.
    for(const auto* e:mono) result.add(*e,pose.Project(e->Xw,e->cam_idx),e->level()==0);
    for(const auto* e:stereo) result.add(*e,pose.ProjectStereo(e->Xw,e->cam_idx),e->level()==0);
    return result;
}

inline std::ofstream& turn_bias_trace() {
    static std::ofstream out=[] {
        std::ofstream file;
        if(const char* path=std::getenv("RM27_ORB_FRAME_BIAS_TRACE"); path && *path) {
            file.open(path);
            if(file) file<<std::setprecision(17)
                <<"exposure_sim_us,frame_id,anchor,anchor_id,anchor_sim_us,motion_dt_s,bias_dt_s,"
                <<"gyro_bias_cov,accel_bias_cov,"
                <<"dp_x,dp_y,dp_z,dv_x,dv_y,dv_z,dr_x,dr_y,dr_z,"
                <<"anchor_pos_x,anchor_pos_y,anchor_pos_z,anchor_vel_x,anchor_vel_y,anchor_vel_z,"
                <<"gravity_x,gravity_y,gravity_z,"
                <<"pre_pos_x,pre_pos_y,pre_pos_z,pre_vel_x,pre_vel_y,pre_vel_z,"
                <<"post_pos_x,post_pos_y,post_pos_z,post_vel_x,post_vel_y,post_vel_z,"
                <<"anchor_bg_x,anchor_bg_y,anchor_bg_z,anchor_ba_x,anchor_ba_y,anchor_ba_z,"
                <<"pre_bg_x,pre_bg_y,pre_bg_z,pre_ba_x,pre_ba_y,pre_ba_z,"
                <<"post_bg_x,post_bg_y,post_bg_z,post_ba_x,post_ba_y,post_ba_z,"
                <<"pre_count,pre_unusable,pre_inliers,pre_rms_px,pre_chi2,"
                <<"post_count,post_unusable,post_inliers,post_rms_px,post_chi2\n";
        }
        return file;
    }();
    return out;
}

inline void write_turn_bias_trace(const std::string& row) {
    static std::mutex mutex;
    const std::lock_guard<std::mutex> lock(mutex);
    turn_bias_trace() << row;
}

template<class V>
void trace_vec(std::ostream& out, const V& v) { out<<','<<v[0]<<','<<v[1]<<','<<v[2]; }

inline void trace_residual(std::ostream& out, const VisualResidual& r) {
    out<<','<<r.finite<<','<<r.unusable<<','<<r.inliers<<','<<r.rms()<<','<<r.sum_chi2;
}
}
