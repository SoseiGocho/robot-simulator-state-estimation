#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_ANGLE_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_ANGLE_HPP

#include <cmath>

namespace robot_simulator_state_estimation {

namespace detail {

// Wrap an angle into [-pi, pi]. Angles already in range are returned unchanged.
inline double normalize_angle(double angle) {
    constexpr double kPi = 3.14159265358979323846;
    if (angle > kPi || angle < -kPi) {
        return std::atan2(std::sin(angle), std::cos(angle));
    }
    return angle;
}

}  // namespace detail

}  // namespace robot_simulator_state_estimation

#endif
