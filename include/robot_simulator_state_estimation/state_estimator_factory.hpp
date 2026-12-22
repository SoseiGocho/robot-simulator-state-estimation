#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_STATE_ESTIMATOR_FACTORY_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_STATE_ESTIMATOR_FACTORY_HPP

#include <memory>
#include <stdexcept>
#include <string>

#include "robot_simulator_state_estimation/config.hpp"
#include "robot_simulator_state_estimation/integrator.hpp"
#include "robot_simulator_state_estimation/kalman_filter.hpp"
#include "robot_simulator_state_estimation/kinematics.hpp"
#include "robot_simulator_state_estimation/noise_model.hpp"
#include "robot_simulator_state_estimation/state_estimator.hpp"

namespace robot_simulator_state_estimation {

// Build the state estimator selected by `config.type` ("ekf" or "kf";
// validated upstream by validate_experiment_config). The factory derives the
// filter's initial covariance P0 = diag(p0^2) and process-noise spectral
// density q_density = diag(q_x, q_y, q_theta) from the config; Q = diag(q^2
// * dt) is rebuilt inside the filter on every predict call. Both types
// construct a KalmanFilter with an explicit integrator built by
// create_integrator from `config.integrator` (default "rk4"): "ekf" wraps the
// unicycle kinematics, "kf" wraps the fixed theta = 0 linearization of the
// unicycle model. The combination "kf" + "exact" is rejected upstream by
// config validation; the factory guards it here as well because
// ExperimentRunner can be constructed directly from C++ without validation.
// `observation_covariance` is the observation-noise covariance R already
// derived by the caller (explicit r_x / r_y settings, else the GPS noise
// model's covariance, else zero); it is passed through unchanged.
// `control_covariance` is the control-noise covariance Sigma_u added to Q as
// G * Sigma_u * G^T on every predict call (encoder-quantization velocity
// covariance when odometry is fused); it defaults to zero, leaving Q
// process-noise-only.
// Throws std::invalid_argument for an unknown type, an unknown integrator
// name, or "kf" + "exact".
inline std::unique_ptr<StateEstimator> create_state_estimator(
    const EstimatorConfig& config,
    const State& initial_state,
    const Eigen::Matrix2d& observation_covariance,
    const Eigen::Matrix2d& control_covariance = Eigen::Matrix2d::Zero()) {
    Eigen::Matrix3d q_density = Eigen::Matrix3d::Zero();
    q_density(0, 0) = config.q_x;
    q_density(1, 1) = config.q_y;
    q_density(2, 2) = config.q_theta;
    Eigen::Matrix3d P0 = Eigen::Matrix3d::Zero();
    P0(0, 0) = config.p0_x * config.p0_x;
    P0(1, 1) = config.p0_y * config.p0_y;
    P0(2, 2) = config.p0_theta * config.p0_theta;

    if (config.type == "ekf") {
        return std::make_unique<KalmanFilter>(
            initial_state, P0, q_density, observation_covariance,
            create_integrator(config.integrator,
                              std::make_unique<UnicycleKinematics>()),
            control_covariance);
    }
    if (config.type == "kf") {
        if (config.integrator == "exact") {
            throw std::invalid_argument(
                "create_state_estimator: integrator 'exact' is not supported "
                "for estimator type 'kf'");
        }
        return std::make_unique<KalmanFilter>(
            initial_state, P0, q_density, observation_covariance,
            create_integrator(config.integrator,
                              std::make_unique<LinearizedUnicycleKinematics>()),
            control_covariance);
    }
    throw std::invalid_argument("create_state_estimator: unknown estimator type '" +
                                config.type + "'");
}

// Derive the observation-noise covariance R for the state estimator. When
// both r_x and r_y are set, R = diag(r_x^2, r_y^2) (off-diagonal zero).
// Otherwise R falls back to the GPS noise model's covariance, or to zero when
// no GPS noise model is available. When only one of r_x / r_y is set, the
// GPS fallback is used and `warning` is filled with a message (the caller
// owns the "Warning: " prefix and any newline); in every other case `warning`
// is cleared.
inline Eigen::Matrix2d derive_observation_covariance(const EstimatorConfig& est,
                                                     const NoiseModel* gps_noise,
                                                     std::string& warning) {
    if (est.r_x.has_value() != est.r_y.has_value()) {
        warning = "only one of estimator.r_x / estimator.r_y is set; "
                  "R is derived from the GPS noise covariance instead.";
    } else {
        warning.clear();
    }

    if (est.r_x.has_value() && est.r_y.has_value()) {
        Eigen::Matrix2d R = Eigen::Matrix2d::Zero();
        R(0, 0) = *est.r_x * *est.r_x;
        R(1, 1) = *est.r_y * *est.r_y;
        return R;
    }
    return gps_noise ? gps_noise->covariance() : Eigen::Matrix2d::Zero();
}

}  // namespace robot_simulator_state_estimation

#endif
