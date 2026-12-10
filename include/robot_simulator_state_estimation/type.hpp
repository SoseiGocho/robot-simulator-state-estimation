#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_TYPE_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_TYPE_HPP

#include <Eigen/Dense>
#include <cstdint>
#include <string>
#include <vector>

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

// Observation-noise settings for a sensor. `types` lists the noise
// components to sum, in order; the parameters of each component are read
// from the matching field (`sigma` for "gaussian", `range` for "uniform",
// `spike_probability` / `spike_sigma` for "spike").
// See noise_model.hpp for the meaning of the parameters.
struct NoiseConfig {
    bool enabled = true;
    std::vector<std::string> types = {"gaussian"};
    double sigma = 0.1;  // per-axis standard deviation [m] (gaussian)
    double range = 0.2;  // half-width [m] (uniform)
    double spike_probability = 0.05;  // per-axis spike probability (spike; in [0, 1])
    double spike_sigma = 1.0;         // spike amplitude std [m] (spike; >= 0)
};

}

#endif
