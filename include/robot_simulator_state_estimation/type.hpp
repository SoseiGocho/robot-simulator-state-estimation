#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_TYPE_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_TYPE_HPP

#include <Eigen/Dense>
#include <cstdint>
#include <optional>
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
    // nullopt = unbounded (program-set only; JSON absence keeps the 10.0 default).
    std::optional<double> duration = 10.0;
    std::uint32_t seed = 42;
    // Integrator selection for the true trajectory: "euler", "rk4" or
    // "exact". Consumed by the experiment runner, which builds the
    // Integrator object; Simulator itself takes an injected object.
    std::string integrator = "exact";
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

// Process-noise settings for the true trajectory. Each sigma is a
// continuous-time noise spectral density: the standard deviation of the
// noise added per step is sigma * sqrt(dt). `enabled` is consulted by the
// caller to decide whether process noise is applied at all.
// See process_noise.hpp for the meaning of the parameters.
struct ProcessNoiseConfig {
    bool enabled = false;
    double sigma_x = 0.1;      // noise spectral density [m/sqrt(s)]
    double sigma_y = 0.1;      // noise spectral density [m/sqrt(s)]
    double sigma_theta = 0.1;  // noise spectral density [rad/sqrt(s)]
};

}

#endif
