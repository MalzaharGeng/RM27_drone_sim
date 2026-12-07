#pragma once

#include <cmath>

namespace rm27_sitl {
// The mature VIO map serves a fixed flight reference. Leave room below the
// downstream 65 mm static discontinuity allowance for genuine frame motion,
// changes in orientation, and the IMU prediction from this keyframe.
inline constexpr double kMatureLocalBAMaxAnchorCorrectionM = 0.04;

inline bool accept_mature_local_ba_anchor(double correction_m)
{
    return std::isfinite(correction_m) && correction_m >= 0.0 &&
           correction_m <= kMatureLocalBAMaxAnchorCorrectionM;
}
}
