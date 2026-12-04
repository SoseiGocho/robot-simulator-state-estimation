#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_TYPE_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_TYPE_HPP

#include <Eigen/Dense>
#include <cstdint>

namespace robot_simulator_state_estimation {

// State: (x, y, theta)
using State = Eigen::Vector3d;
// Control: (linear velocity, angular velocity)
using Control = Eigen::Vector2d;
// Observation: (x, y)
using Observation = Eigen::Vector2d;

struct SimulationConfig {
    double dt = 0.01;
    double duration = 10.0;
    std::uint32_t seed = 42;
};

}

#endif
