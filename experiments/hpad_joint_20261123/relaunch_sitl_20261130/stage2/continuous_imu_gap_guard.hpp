#pragma once

#include <cstdint>

// f04 Gazebo IMU runs at 250 Hz. Never integrate across more than
// five expected sample periods. Reseed with the first real observation;
// do not manufacture acceleration for the interval that was not observed.
namespace rm27_sitl
{
constexpr uint64_t imu_max_sample_interval_us = 20000;

constexpr bool imu_interval_valid(uint64_t previous, uint64_t current)
{
    return previous != 0 && current > previous && current - previous <= imu_max_sample_interval_us;
}
}
