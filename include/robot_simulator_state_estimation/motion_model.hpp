#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_MOTION_MODEL_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_MOTION_MODEL_HPP

#include <cmath>

#include "robot_simulator_state_estimation/angle.hpp"
#include "robot_simulator_state_estimation/type.hpp"

namespace robot_simulator_state_estimation {

class MotionModel {
public:
    // Integrates one step with constant control. Theta is wrapped into [-pi, pi].
    State predict(const State& state, const Control& control, double dt) const {
        const double v = control[0];
        const double w = control[1];
        State next = state;
        next[0] = state[0] + v * std::cos(state[2]) * dt;
        next[1] = state[1] + v * std::sin(state[2]) * dt;
        next[2] = detail::normalize_angle(state[2] + w * dt);
        return next;
    }
};

}

#endif
