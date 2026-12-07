#include <Eigen/Dense>
#include "continuous_orb_frame_bias_trace.hpp"

#include <iostream>
#include <set>
#include <thread>
#include <vector>

struct Interval {
    Eigen::Matrix<double,15,15> C=Eigen::Matrix<double,15,15>::Zero();
};

struct VisualEdge {
    const Eigen::Vector3d Xw;
    const int cam_idx=0;
    const int stage=0;
    int level() const {return stage;}
    Eigen::Vector2d measurement() const {return Eigen::Vector2d(2,3);}
    Eigen::Matrix2d information() const {return 2*Eigen::Matrix2d::Identity();}
};

struct StereoEdge {
    const Eigen::Vector3d Xw;
    const int cam_idx=0;
    const int stage=0;
    int level() const {return stage;}
    Eigen::Vector3d measurement() const {return Eigen::Vector3d(2,3,1);}
    Eigen::Matrix3d information() const {return 3*Eigen::Matrix3d::Identity();}
};

struct Pose {
    Eigen::Vector2d Project(const Eigen::Vector3d& x,int) const {return x.head<2>();}
    Eigen::Vector3d ProjectStereo(const Eigen::Vector3d& x,int) const {return x;}
};

int main() {
    using rm27_sitl::bias_walk_information;
    using rm27_sitl::visual_residual;
    const auto near=[](double a,double b){return std::abs(a-b)<1e-10;};
    Interval frame,kf;
    frame.C(9,9)=.25; frame.C(10,10)=.5; frame.C(11,11)=1.;
    frame.C(12,12)=1.; frame.C(13,13)=2.; frame.C(14,14)=4.;
    kf.C=8*frame.C;
    // A long keyframe span has eight times the variance of this interval.
    // Its information would underestimate both of the frame edge weights.
    if(!near(bias_walk_information<9>(frame)(0,0),4.) ||
       !near(bias_walk_information<12>(frame)(2,2),.25) ||
       !bias_walk_information<9>(frame).isApprox(8*bias_walk_information<9>(kf)) ||
       !bias_walk_information<12>(frame).isApprox(8*bias_walk_information<12>(kf)))
        return 1;
    const VisualEdge mono{Eigen::Vector3d(1,3,2)};
    const StereoEdge stereo{Eigen::Vector3d(2,1,1),0,1};
    const StereoEdge invalid{Eigen::Vector3d(2,1,std::numeric_limits<double>::infinity())};
    const auto r=visual_residual(Pose{},std::vector{&mono},std::vector{&stereo,&invalid});
    if(r.finite!=2 || r.unusable!=1 || r.inliers!=1 || !near(r.rms(),std::sqrt(2.5))
       || !near(r.sum_chi2,14.) || stereo.level()!=1 || mono.level()!=0)
        return 2;

    // Exercise simultaneous first use: the previous per-thread streams
    // each truncated the same file, even though every CSV row was valid.
    if(const char* path=std::getenv("RM27_ORB_FRAME_BIAS_TRACE")) {
        std::vector<std::thread> producers;
        std::set<std::string> expected;
        for(int i=0;i<8;++i) {
            for(int j=0;j<24;++j)
                expected.insert(std::to_string(i)+","+std::to_string(j));
            producers.emplace_back([i] {
                for(int j=0;j<24;++j)
                    rm27_sitl::write_turn_bias_trace(std::to_string(i)+","+std::to_string(j)+"\n");
            });
        }
        for(auto& t:producers) t.join();
        rm27_sitl::turn_bias_trace().flush();
        std::ifstream trace(path);
        std::string line;
        if(!std::getline(trace,line) || line.find("exposure_sim_us,frame_id,anchor,")!=0) return 3;
        while(std::getline(trace,line))
            if(expected.erase(line)!=1) return 4;
        if(!expected.empty()) return 5;
    }
}
