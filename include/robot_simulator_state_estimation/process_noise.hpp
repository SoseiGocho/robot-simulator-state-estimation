#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_PROCESS_NOISE_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_PROCESS_NOISE_HPP

#include <Eigen/Dense>
#include <cmath>
#include <memory>
#include <random>
#include <stdexcept>

#include "robot_simulator_state_estimation/rng_streams.hpp"
#include "robot_simulator_state_estimation/type.hpp"

namespace robot_simulator_state_estimation {

// Abstract process-noise model. A process-noise model perturbs the true
// state after a deterministic transition; it is applied externally (e.g. by
// NoisySimulator) rather than inside the simulator, so the simulator stays
// deterministic and the noise can be swapped per experiment. All randomness
// comes from the injected `RngStreams`, so implementations are stateless with
// respect to the state.
class ProcessNoiseModel {
public:
    virtual ~ProcessNoiseModel() = default;

    // Returns `state` perturbed by one noise sample drawn from `streams`.
    virtual State apply(const State& state, double dt, RngStreams& streams) const = 0;

    // Covariance of the added noise over one step of length `dt` (the true
    // second moment of the perturbation). State estimators do NOT consume this:
    // they take an independent process-noise spectral density (estimator.q_*)
    // so that filter/true-noise mismatch experiments remain possible.
    virtual Eigen::Matrix3d covariance(double dt) const = 0;
};

// Per-component Gaussian process noise: adds an independent
// N(0, sigma^2 * dt) perturbation to each component of the state. The sigmas
// are continuous-time noise spectral densities, so the per-step standard
// deviation is sigma * sqrt(dt). A sigma of 0 leaves that component unchanged
// and draws no randomness. Each axis draws from its own named stream
// (rng_stream_names::process_x / process_y / process_theta), so perturbing
// one axis never affects another axis's realization.
class GaussianProcessNoise final : public ProcessNoiseModel {
public:
    // Each sigma is a continuous-time noise spectral density and must be
    // non-negative. Throws std::invalid_argument if any sigma is negative or
    // NaN.
    explicit GaussianProcessNoise(double sigma_x, double sigma_y, double sigma_theta)
        : sigma_x_(sigma_x), sigma_y_(sigma_y), sigma_theta_(sigma_theta) {
        if (!(sigma_x >= 0.0)) {
            throw std::invalid_argument("GaussianProcessNoise: sigma_x must be non-negative");
        }
        if (!(sigma_y >= 0.0)) {
            throw std::invalid_argument("GaussianProcessNoise: sigma_y must be non-negative");
        }
        if (!(sigma_theta >= 0.0)) {
            throw std::invalid_argument("GaussianProcessNoise: sigma_theta must be non-negative");
        }
    }

    State apply(const State& state, double dt, RngStreams& streams) const override {
        State perturbed = state;
        // std::normal_distribution requires a positive standard deviation,
        // so each distribution is only constructed when its sigma > 0.
        if (sigma_x_ > 0.0) {
            std::normal_distribution<double> dist(0.0, sigma_x_ * std::sqrt(dt));
            perturbed[0] += dist(streams.stream(rng_stream_names::process_x));
        }
        if (sigma_y_ > 0.0) {
            std::normal_distribution<double> dist(0.0, sigma_y_ * std::sqrt(dt));
            perturbed[1] += dist(streams.stream(rng_stream_names::process_y));
        }
        if (sigma_theta_ > 0.0) {
            std::normal_distribution<double> dist(0.0, sigma_theta_ * std::sqrt(dt));
            perturbed[2] += dist(streams.stream(rng_stream_names::process_theta));
        }
        return perturbed;
    }

    Eigen::Matrix3d covariance(double dt) const override {
        const Eigen::Vector3d variances(sigma_x_ * sigma_x_ * dt, sigma_y_ * sigma_y_ * dt,
                                        sigma_theta_ * sigma_theta_ * dt);
        return variances.asDiagonal();
    }

private:
    double sigma_x_;
    double sigma_y_;
    double sigma_theta_;
};

// Builds a process-noise model from `config` (v1: gaussian only). Throws
// std::invalid_argument if a sigma is out of its valid range or NaN.
inline std::unique_ptr<ProcessNoiseModel> create_process_noise_model(
    const ProcessNoiseConfig& config) {
    return std::make_unique<GaussianProcessNoise>(config.sigma_x, config.sigma_y,
                                                  config.sigma_theta);
}

}  // namespace robot_simulator_state_estimation

#endif
