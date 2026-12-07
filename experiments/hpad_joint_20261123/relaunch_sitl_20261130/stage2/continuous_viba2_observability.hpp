#pragma once
#include <Eigen/Eigenvalues>
#include <cmath>
#include <cstddef>

namespace rm27_sitl {
// The first two unknowns are horizontal gravity (world); the last three
// are accelerometer bias (body). At constant heading these can cancel.
class Viba2Excitation {
public:
    static constexpr double minimum_ratio=.05; // condition number <= 20.
    void add(const Eigen::Matrix3d& world_from_body) {
        if (!world_from_body.allFinite() ||
            !(world_from_body.transpose()*world_from_body).isApprox(Eigen::Matrix3d::Identity(),1.e-3) ||
            std::abs(world_from_body.determinant()-1.)>1.e-3) {
            valid_=false;
            return;
        }
        Eigen::Matrix<double,3,5> J;
        J.leftCols<2>()=Eigen::Matrix3d::Identity().leftCols<2>();
        J.rightCols<3>()=world_from_body;
        gram_+=J.transpose()*J;
        ++count_;
    }
    std::size_t count() const {return count_;}
    double ratio() const {
        if (!valid_ || count_<10) return 0.;
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double,5,5>> eig(gram_,Eigen::EigenvaluesOnly);
        if (eig.info()!=Eigen::Success || eig.eigenvalues()[4]<=0.) return 0.;
        return std::sqrt(std::max(0.,eig.eigenvalues()[0]/eig.eigenvalues()[4]));
    }
    bool qualified() const {return ratio()>=minimum_ratio;}
private:
    Eigen::Matrix<double,5,5> gram_=Eigen::Matrix<double,5,5>::Zero();
    std::size_t count_=0;
    bool valid_=true;
};
}
