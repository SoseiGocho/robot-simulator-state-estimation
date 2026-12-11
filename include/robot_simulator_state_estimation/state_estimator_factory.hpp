#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_STATE_ESTIMATOR_FACTORY_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_STATE_ESTIMATOR_FACTORY_HPP

#include <memory>
#include <stdexcept>

#include "robot_simulator_state_estimation/config.hpp"
#include "robot_simulator_state_estimation/extended_kalman_filter.hpp"
#include "robot_simulator_state_estimation/linear_kalman_filter.hpp"
#include "robot_simulator_state_estimation/state_estimator.hpp"

namespace robot_simulator_state_estimation {

// Build the state estimator selected by `config.type` ("ekf" or "kf";
// validated upstream by validate_experiment_config). The factory derives the
// filter's initial covariance P0 = diag(p0^2) and process-noise spectral
// density q_density = diag(q_x, q_y, q_theta) from the config; Q = diag(q^2
// * dt) is rebuilt inside the filter on every predict call.
// `observation_covariance` is the observation-noise covariance R already
// derived by the caller (explicit r_x / r_y settings, else the GPS noise
// model's covariance, else zero); it is passed through unchanged.
// Throws std::invalid_argument for an unknown type.
inline std::unique_ptr<StateEstimator> create_state_estimator(
    const EstimatorConfig& config,
    const State& initial_state,
    const Eigen::Matrix2d& observation_covariance) {
    Eigen::Matrix3d q_density = Eigen::Matrix3d::Zero();
    q_density(0, 0) = config.q_x;
    q_density(1, 1) = config.q_y;
    q_density(2, 2) = config.q_theta;
    Eigen::Matrix3d P0 = Eigen::Matrix3d::Zero();
    P0(0, 0) = config.p0_x * config.p0_x;
    P0(1, 1) = config.p0_y * config.p0_y;
    P0(2, 2) = config.p0_theta * config.p0_theta;

    if (config.type == "ekf") {
        return std::make_unique<ExtendedKalmanFilter>(initial_state, P0, q_density,
                                                      observation_covariance);
    }
    if (config.type == "kf") {
        return std::make_unique<LinearKalmanFilter>(initial_state, P0, q_density,
                                                    observation_covariance);
    }
    throw std::invalid_argument("create_state_estimator: unknown estimator type '" +
                                config.type + "'");
}

}  // namespace robot_simulator_state_estimation

#endif
