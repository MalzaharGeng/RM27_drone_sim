#include "continuous_orb_local_ba_guard.hpp"

#include <cmath>
#include <iostream>
#include <limits>

int main()
{
    using rm27_sitl::accept_mature_local_ba_anchor;
    const auto check = [](double correction, bool want) {
        if (accept_mature_local_ba_anchor(correction) == want) return true;
        std::cerr << "unexpected decision for " << correction << " m\n";
        return false;
    };
    return !(check(0., true) && check(std::hypot(.012, -.016, .005), true) &&
             check(.04, true) && check(std::hypot(.034, -.026, .020), false) &&
             check(.096, false) && check(-.01, false) &&
             check(std::numeric_limits<double>::infinity(), false) &&
             check(std::numeric_limits<double>::quiet_NaN(), false));
}
