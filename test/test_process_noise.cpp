#include "robot_simulator_state_estimation/process_noise.hpp"
#include "robot_simulator_state_estimation/type.hpp"

#include <Eigen/Dense>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <random>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

namespace rsse = robot_simulator_state_estimation;

namespace {

constexpr double kTol = 1e-12;
constexpr int kSamples = 100000;
constexpr std::uint32_t kSeed = 12345;
constexpr double kDt = 0.01;

double mean_of(const std::vector<double>& values) {
    const double sum = std::accumulate(values.begin(), values.end(), 0.0);
    return sum / static_cast<double>(values.size());
}

double sample_stddev(const std::vector<double>& values) {
    const double m = mean_of(values);
    double sum_sq = 0.0;
    for (const double v : values) {
        sum_sq += (v - m) * (v - m);
    }
    return std::sqrt(sum_sq / static_cast<double>(values.size() - 1));
}

}  // namespace

// Zero sigmas leave the state unchanged and draw no randomness.
TEST(GaussianProcessNoiseTest, ZeroSigmasAreNoOp) {
    rsse::GaussianProcessNoise noise(0.0, 0.0, 0.0);
    std::mt19937 rng_a(kSeed);
    std::mt19937 rng_b(kSeed);
    const rsse::State state{1.0, -2.0, 0.5};

    const rsse::State out = noise.apply(state, kDt, rng_a);
    EXPECT_TRUE(rsse::State(out).isApprox(state, kTol));
    // No randomness consumed: rng_a still matches a fresh rng_b.
    std::normal_distribution<double> dist_a(0.0, 1.0);
    std::normal_distribution<double> dist_b(0.0, 1.0);
    EXPECT_DOUBLE_EQ(dist_a(rng_a), dist_b(rng_b));
}

// Covariance is diag(sigma_x^2*dt, sigma_y^2*dt, sigma_theta^2*dt).
TEST(GaussianProcessNoiseTest, CovarianceIsDiagonalSigmaSquaredTimesDt) {
    rsse::GaussianProcessNoise noise(0.1, 0.2, 0.3);
    const double dt = kDt;
    const Eigen::Matrix3d expected =
        (Eigen::Vector3d() << 0.01 * dt, 0.04 * dt, 0.09 * dt).finished().asDiagonal();
    EXPECT_TRUE(noise.covariance(dt).isApprox(expected, kTol));
}

// Two RNGs with the same seed produce identical perturbations.
TEST(GaussianProcessNoiseTest, SameSeedReproduces) {
    rsse::GaussianProcessNoise noise(0.1, 0.2, 0.3);
    std::mt19937 rng_a(kSeed);
    std::mt19937 rng_b(kSeed);
    const rsse::State state{1.0, -2.0, 0.5};

    for (int i = 0; i < 10; ++i) {
        const rsse::State out_a = noise.apply(state, kDt, rng_a);
        const rsse::State out_b = noise.apply(state, kDt, rng_b);
        EXPECT_TRUE(out_a.isApprox(out_b, kTol));
    }
}

// Different seeds produce different perturbations.
TEST(GaussianProcessNoiseTest, DifferentSeedsDiffer) {
    rsse::GaussianProcessNoise noise(0.1, 0.2, 0.3);
    std::mt19937 rng_a(1u);
    std::mt19937 rng_b(2u);
    const rsse::State state{0.0, 0.0, 0.0};

    bool any_differs = false;
    for (int i = 0; i < 10 && !any_differs; ++i) {
        const rsse::State out_a = noise.apply(state, kDt, rng_a);
        const rsse::State out_b = noise.apply(state, kDt, rng_b);
        any_differs = !out_a.isApprox(out_b, kTol);
    }
    EXPECT_TRUE(any_differs);
}

// Each component's sample standard deviation matches sigma * sqrt(dt)
// (equivalently, the per-component variance matches sigma^2 * dt).
TEST(GaussianProcessNoiseTest, PerComponentStdMatches) {
    constexpr double kSigmaX = 0.1;
    constexpr double kSigmaY = 0.2;
    constexpr double kSigmaTheta = 0.3;
    rsse::GaussianProcessNoise noise(kSigmaX, kSigmaY, kSigmaTheta);
    std::mt19937 rng(kSeed);

    std::vector<double> xs;
    std::vector<double> ys;
    std::vector<double> thetas;
    xs.reserve(kSamples);
    ys.reserve(kSamples);
    thetas.reserve(kSamples);
    for (int i = 0; i < kSamples; ++i) {
        const rsse::State out = noise.apply(rsse::State::Zero(), kDt, rng);
        xs.push_back(out[0]);
        ys.push_back(out[1]);
        thetas.push_back(out[2]);
    }

    // Relative tolerance 0.05 on the standard deviation.
    const double std_x = kSigmaX * std::sqrt(kDt);
    const double std_y = kSigmaY * std::sqrt(kDt);
    const double std_theta = kSigmaTheta * std::sqrt(kDt);
    EXPECT_NEAR(sample_stddev(xs), std_x, 0.05 * std_x);
    EXPECT_NEAR(sample_stddev(ys), std_y, 0.05 * std_y);
    EXPECT_NEAR(sample_stddev(thetas), std_theta, 0.05 * std_theta);
}

// Components consume randomness in the fixed order x -> y -> theta (the
// behavior contract, for cross-version reproducibility of saved data): each
// component's perturbation equals the corresponding sequential draw from a
// fresh RNG, with one distribution per component.
TEST(GaussianProcessNoiseTest, DrawOrderIsXThenYThenTheta) {
    constexpr double kSigmaX = 0.1;
    constexpr double kSigmaY = 0.2;
    constexpr double kSigmaTheta = 0.3;
    rsse::GaussianProcessNoise noise(kSigmaX, kSigmaY, kSigmaTheta);
    std::mt19937 rng(kSeed);
    const rsse::State state{1.0, -2.0, 0.5};

    const rsse::State out = noise.apply(state, kDt, rng);

    // Mirror the contract with a fresh RNG: draw x, then y, then theta.
    std::mt19937 fresh(kSeed);
    std::normal_distribution<double> dist_x(0.0, kSigmaX * std::sqrt(kDt));
    std::normal_distribution<double> dist_y(0.0, kSigmaY * std::sqrt(kDt));
    std::normal_distribution<double> dist_theta(0.0, kSigmaTheta * std::sqrt(kDt));
    EXPECT_DOUBLE_EQ(out[0], state[0] + dist_x(fresh));
    EXPECT_DOUBLE_EQ(out[1], state[1] + dist_y(fresh));
    EXPECT_DOUBLE_EQ(out[2], state[2] + dist_theta(fresh));
}

// A negative or NaN sigma is a programming error and is rejected (per
// component).
TEST(GaussianProcessNoiseTest, InvalidSigmaThrows) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(rsse::GaussianProcessNoise(-0.1, 0.1, 0.1), std::invalid_argument);
    EXPECT_THROW(rsse::GaussianProcessNoise(0.1, -0.1, 0.1), std::invalid_argument);
    EXPECT_THROW(rsse::GaussianProcessNoise(0.1, 0.1, -0.1), std::invalid_argument);
    EXPECT_THROW(rsse::GaussianProcessNoise(nan, 0.1, 0.1), std::invalid_argument);
    EXPECT_THROW(rsse::GaussianProcessNoise(0.1, nan, 0.1), std::invalid_argument);
    EXPECT_THROW(rsse::GaussianProcessNoise(0.1, 0.1, nan), std::invalid_argument);
}

// --- create_process_noise_model ---

// The factory builds a GaussianProcessNoise from the config (enabled is not
// consulted).
TEST(ProcessNoiseFactoryTest, CreatesGaussianModel) {
    rsse::ProcessNoiseConfig config;  // enabled is not consulted
    const auto model = rsse::create_process_noise_model(config);
    ASSERT_NE(model, nullptr);
    const double dt = kDt;
    // DiagonalWrapper is not a matrix expression, so bind it to a Matrix3d
    // before comparing.
    const Eigen::Matrix3d expected =
        (Eigen::Vector3d() << 0.1 * 0.1 * dt, 0.1 * 0.1 * dt, 0.1 * 0.1 * dt)
            .finished()
            .asDiagonal();
    EXPECT_TRUE(model->covariance(dt).isApprox(expected, kTol));
}

// A negative sigma is rejected (propagated from the component).
TEST(ProcessNoiseFactoryTest, NegativeSigmaThrows) {
    rsse::ProcessNoiseConfig config;
    config.sigma_theta = -0.1;
    EXPECT_THROW(rsse::create_process_noise_model(config), std::invalid_argument);
}
