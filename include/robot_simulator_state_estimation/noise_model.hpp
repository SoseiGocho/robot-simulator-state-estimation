#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_NOISE_MODEL_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_NOISE_MODEL_HPP

#include <Eigen/Dense>
#include <random>
#include <stdexcept>

#include "robot_simulator_state_estimation/type.hpp"

namespace robot_simulator_state_estimation {

// Abstract observation-noise model. A noise model perturbs a clean
// observation; it is applied externally (e.g. by the experiment runner)
// rather than inside a sensor, so sensors stay noise-free and the noise can
// be swapped per experiment. All randomness comes from `rng`, so
// implementations are stateless with respect to the observation.
class NoiseModel {
public:
    virtual ~NoiseModel() = default;

    // Returns `clean` perturbed by one noise sample drawn from `rng`.
    virtual Observation apply(const Observation& clean, std::mt19937& rng) const = 0;

    // Covariance of the added noise [m^2]. State estimators use this as the
    // observation-noise matrix (R).
    virtual Eigen::Matrix2d covariance() const = 0;
};

// Isotropic Gaussian noise: adds an independent N(0, sigma^2) perturbation
// to each axis of the observation. A sigma of 0 leaves the observation
// unchanged and draws no randomness.
class GaussianNoise final : public NoiseModel {
public:
    // `sigma` is the per-axis noise standard deviation [m] and must be
    // non-negative. Throws std::invalid_argument if sigma is negative.
    explicit GaussianNoise(double sigma) : sigma_(sigma) {
        if (sigma < 0.0) {
            throw std::invalid_argument("GaussianNoise: sigma must be non-negative");
        }
    }

    Observation apply(const Observation& clean, std::mt19937& rng) const override {
        if (sigma_ == 0.0) {
            return clean;
        }
        // std::normal_distribution requires a positive standard deviation,
        // so it is only constructed when sigma > 0.
        std::normal_distribution<double> dist(0.0, sigma_);
        Observation noisy = clean;
        noisy[0] += dist(rng);
        noisy[1] += dist(rng);
        return noisy;
    }

    Eigen::Matrix2d covariance() const override {
        return sigma_ * sigma_ * Eigen::Matrix2d::Identity();
    }

private:
    double sigma_;
};

}  // namespace robot_simulator_state_estimation

#endif