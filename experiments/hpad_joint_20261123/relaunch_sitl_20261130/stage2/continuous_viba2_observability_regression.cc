#include "continuous_viba2_observability.hpp"
#include <Eigen/Geometry>
#include <limits>

int main() {
    rm27_sitl::Viba2Excitation originally_weak, rotated, too_few, malformed;
    for (int i=0;i<40;++i) {
        const double t=i/40.;
        const auto pitch=Eigen::AngleAxisd(.046*std::sin(2*std::acos(-1.)*t),Eigen::Vector3d::UnitY());
        const auto yaw=Eigen::AngleAxisd(.22*std::sin(2*std::acos(-1.)*t),Eigen::Vector3d::UnitZ());
        originally_weak.add(pitch.toRotationMatrix());
        rotated.add((yaw*pitch).toRotationMatrix());
        malformed.add((yaw*pitch).toRotationMatrix());
        if(i<8) too_few.add((yaw*pitch).toRotationMatrix());
    }
    malformed.add(Eigen::Matrix3d::Constant(std::numeric_limits<double>::quiet_NaN()));
    return originally_weak.qualified() || !rotated.qualified() || too_few.qualified() || malformed.qualified();
}
