#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_NOISE_MODEL_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_NOISE_MODEL_HPP

#include <Eigen/Dense>
#include <cstddef>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "robot_simulator_state_estimation/rng_streams.hpp"
#include "robot_simulator_state_estimation/type.hpp"

namespace robot_simulator_state_estimation {

// Abstract observation-noise model. A noise model perturbs a clean
// observation; it is applied externally (e.g. by the experiment runner)
// rather than inside a sensor, so sensors stay noise-free and the noise can
// be swapped per experiment. All randomness comes from the injected
// `RngStreams`, so implementations are stateless with respect to the
// observation.
class NoiseModel {
public:
    virtual ~NoiseModel() = default;

    // Returns `clean` perturbed by one noise sample drawn from `streams`.
    virtual Observation apply(const Observation& clean, RngStreams& streams) const = 0;

    // Covariance of the added noise [m^2]. State estimators use this as the
    // observation-noise matrix (R).
    virtual Eigen::Matrix2d covariance() const = 0;
};

// Isotropic Gaussian noise: adds an independent N(0, sigma^2) perturbation
// to each axis of the observation. A sigma of 0 leaves the observation
// unchanged and draws no randomness. Each axis draws from its own named
// stream, so perturbing one axis never affects another axis's realization.
class GaussianNoise final : public NoiseModel {
public:
    // `sigma` is the per-axis noise standard deviation [m] and must be
    // non-negative. `name_x` / `name_y` are the full names of the per-axis
    // RNG streams this component draws from; they are compile-time constants
    // (rng_stream_names) and must outlive the component. Throws
    // std::invalid_argument if sigma is negative or NaN.
    GaussianNoise(double sigma, std::string_view name_x, std::string_view name_y)
        : sigma_(sigma), name_x_(name_x), name_y_(name_y) {
        if (!(sigma >= 0.0)) {
            throw std::invalid_argument("GaussianNoise: sigma must be non-negative");
        }
    }

    Observation apply(const Observation& clean, RngStreams& streams) const override {
        if (sigma_ == 0.0) {
            return clean;
        }
        // std::normal_distribution may cache a generated value, so each axis
        // gets its own distribution object to keep the per-axis streams
        // independent.
        std::normal_distribution<double> dist_x(0.0, sigma_);
        std::normal_distribution<double> dist_y(0.0, sigma_);
        Observation noisy = clean;
        noisy[0] += dist_x(streams.stream(name_x_));
        noisy[1] += dist_y(streams.stream(name_y_));
        return noisy;
    }

    Eigen::Matrix2d covariance() const override {
        return sigma_ * sigma_ * Eigen::Matrix2d::Identity();
    }

private:
    double sigma_;
    std::string_view name_x_;
    std::string_view name_y_;
};

// Isotropic uniform noise: adds an independent perturbation drawn from
// U(-range, +range) to each axis of the observation. A range of 0 leaves
// the observation unchanged and draws no randomness. Each axis draws from
// its own named stream.
class UniformNoise final : public NoiseModel {
public:
    // `range` is the half-width of the uniform distribution [m] and must be
    // non-negative. `name_x` / `name_y` are the full names of the per-axis
    // RNG streams this component draws from; they are compile-time constants
    // (rng_stream_names) and must outlive the component. Throws
    // std::invalid_argument if range is negative or NaN.
    UniformNoise(double range, std::string_view name_x, std::string_view name_y)
        : range_(range), name_x_(name_x), name_y_(name_y) {
        if (!(range >= 0.0)) {
            throw std::invalid_argument("UniformNoise: range must be non-negative");
        }
    }

    Observation apply(const Observation& clean, RngStreams& streams) const override {
        if (range_ == 0.0) {
            return clean;
        }
        // std::uniform_real_distribution requires a positive range, so it is
        // only constructed when range > 0.
        std::uniform_real_distribution<double> dist(-range_, range_);
        Observation noisy = clean;
        noisy[0] += dist(streams.stream(name_x_));
        noisy[1] += dist(streams.stream(name_y_));
        return noisy;
    }

    Eigen::Matrix2d covariance() const override {
        // Var(U(-a, a)) = a^2 / 3.
        return (range_ * range_ / 3.0) * Eigen::Matrix2d::Identity();
    }

private:
    double range_;
    std::string_view name_x_;
    std::string_view name_y_;
};

// Bernoulli-Gaussian (impulse) noise: each axis independently receives a
// perturbation drawn from N(0, sigma^2) with probability `probability`, and
// nothing otherwise. This models occasional large outliers (e.g. GPS
// multipath spikes) on top of the background noise. A probability of 0 or a
// sigma of 0 leaves the observation unchanged and draws no randomness. Each
// axis draws its coin and its normal from that axis's own named stream.
class SpikeNoise final : public NoiseModel {
public:
    // `probability` is the per-axis, per-observation spike probability and
    // must be in [0, 1]; `sigma` is the standard deviation of the spike
    // amplitude [m] and must be non-negative. `name_x` / `name_y` are the
    // full names of the per-axis RNG streams this component draws from; they
    // are compile-time constants (rng_stream_names) and must outlive the
    // component. Throws std::invalid_argument otherwise (NaN included).
    SpikeNoise(double probability, double sigma, std::string_view name_x, std::string_view name_y)
        : p_(probability), sigma_(sigma), name_x_(name_x), name_y_(name_y) {
        if (!(probability >= 0.0 && probability <= 1.0)) {
            throw std::invalid_argument("SpikeNoise: probability must be in [0, 1]");
        }
        if (!(sigma >= 0.0)) {
            throw std::invalid_argument("SpikeNoise: sigma must be non-negative");
        }
    }

    Observation apply(const Observation& clean, RngStreams& streams) const override {
        if (p_ == 0.0 || sigma_ == 0.0) {
            return clean;
        }
        // std::bernoulli_distribution is stateless, but
        // std::normal_distribution may cache a generated value, so each axis
        // gets its own distribution object to keep the per-axis streams
        // independent.
        std::bernoulli_distribution coin(p_);
        std::normal_distribution<double> dist_x(0.0, sigma_);
        std::normal_distribution<double> dist_y(0.0, sigma_);
        Observation noisy = clean;
        if (coin(streams.stream(name_x_))) noisy[0] += dist_x(streams.stream(name_x_));
        if (coin(streams.stream(name_y_))) noisy[1] += dist_y(streams.stream(name_y_));
        return noisy;
    }

    Eigen::Matrix2d covariance() const override {
        // A sample is exactly 0 with probability 1 - p and N(0, sigma^2)
        // otherwise, so the per-axis second moment is p * sigma^2.
        return p_ * sigma_ * sigma_ * Eigen::Matrix2d::Identity();
    }

private:
    double p_;
    double sigma_;
    std::string_view name_x_;
    std::string_view name_y_;
};

// Sums the perturbations of several noise models by applying them in order.
// The covariance of the composite is the sum of the component covariances
// (valid because the components are independent). Each component draws from
// its own named streams (given at construction), so the listed order does
// not affect the realization for a given seed.
class CompositeNoise final : public NoiseModel {
public:
    // Takes ownership of `components`, which must not be empty. Throws
    // std::invalid_argument if the list is empty.
    explicit CompositeNoise(std::vector<std::unique_ptr<NoiseModel>> components)
        : components_(std::move(components)) {
        if (components_.empty()) {
            throw std::invalid_argument("CompositeNoise: at least one component is required");
        }
    }

    Observation apply(const Observation& clean, RngStreams& streams) const override {
        Observation obs = clean;
        for (const std::unique_ptr<NoiseModel>& component : components_) {
            obs = component->apply(obs, streams);
        }
        return obs;
    }

    Eigen::Matrix2d covariance() const override {
        Eigen::Matrix2d total = Eigen::Matrix2d::Zero();
        for (const std::unique_ptr<NoiseModel>& component : components_) {
            total += component->covariance();
        }
        return total;
    }

private:
    std::vector<std::unique_ptr<NoiseModel>> components_;
};

// Builds a noise model from `config`: one component per entry of `types`,
// each drawing from its own named per-axis streams (the rng_stream_names GPS
// constants). A single type yields that component directly; several types
// yield a CompositeNoise. Throws std::invalid_argument if `types` is empty,
// contains duplicates (which would share one stream and silently reintroduce
// order-dependence), contains an unknown type, or a component parameter
// (sigma / range / spike_probability / spike_sigma) is out of its valid
// range or NaN.
inline std::unique_ptr<NoiseModel> create_noise_model(const NoiseConfig& config) {
    if (config.types.empty()) {
        throw std::invalid_argument("create_noise_model: at least one noise type is required");
    }
    for (std::size_t i = 0; i < config.types.size(); ++i) {
        for (std::size_t j = i + 1; j < config.types.size(); ++j) {
            if (config.types[i] == config.types[j]) {
                throw std::invalid_argument(
                    "create_noise_model: duplicate noise type '" + config.types[i] + "'");
            }
        }
    }
    std::vector<std::unique_ptr<NoiseModel>> components;
    for (const std::string& type : config.types) {
        if (type == "gaussian") {
            components.push_back(std::make_unique<GaussianNoise>(
                config.sigma, rng_stream_names::gps_gaussian_x,
                rng_stream_names::gps_gaussian_y));
        } else if (type == "uniform") {
            components.push_back(std::make_unique<UniformNoise>(
                config.range, rng_stream_names::gps_uniform_x,
                rng_stream_names::gps_uniform_y));
        } else if (type == "spike") {
            components.push_back(std::make_unique<SpikeNoise>(
                config.spike_probability, config.spike_sigma,
                rng_stream_names::gps_spike_x, rng_stream_names::gps_spike_y));
        } else {
            throw std::invalid_argument("create_noise_model: unknown noise type '" + type + "'");
        }
    }
    if (components.size() == 1) {
        return std::move(components[0]);
    }
    return std::make_unique<CompositeNoise>(std::move(components));
}

}  // namespace robot_simulator_state_estimation

#endif