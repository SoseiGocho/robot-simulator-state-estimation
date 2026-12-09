#include "robot_simulator_state_estimation/noise_model.hpp"
#include "robot_simulator_state_estimation/type.hpp"

#include <Eigen/Dense>
#include <cmath>
#include <cstdint>
#include <numeric>
#include <random>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

namespace rsse = robot_simulator_state_estimation;

namespace {

constexpr double kTol = 1e-12;
constexpr int kSamples = 10000;
constexpr std::uint32_t kSeed = 12345;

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

// A sigma of 0 leaves the observation unchanged and draws no randomness.
TEST(NoiseModelTest, ZeroSigmaReturnsCleanObservation) {
    rsse::GaussianNoise noise(0.0);
    std::mt19937 rng(kSeed);
    const rsse::Observation clean{3.5, -2.25};

    const rsse::Observation obs = noise.apply(clean, rng);

    EXPECT_DOUBLE_EQ(obs[0], 3.5);
    EXPECT_DOUBLE_EQ(obs[1], -2.25);
}

// Two RNGs with the same seed produce identical noise sequences.
TEST(NoiseModelTest, SameSeedProducesIdenticalSequence) {
    rsse::GaussianNoise noise(0.5);
    std::mt19937 rng_a(kSeed);
    std::mt19937 rng_b(kSeed);
    const rsse::Observation clean{0.0, 0.0};

    for (int i = 0; i < 10; ++i) {
        const rsse::Observation obs_a = noise.apply(clean, rng_a);
        const rsse::Observation obs_b = noise.apply(clean, rng_b);
        EXPECT_TRUE(obs_a.isApprox(obs_b, kTol));
    }
}

// Different seeds produce different observations.
TEST(NoiseModelTest, DifferentSeedsProduceDifferentObservations) {
    rsse::GaussianNoise noise(1.0);
    std::mt19937 rng_a(1u);
    std::mt19937 rng_b(2u);
    const rsse::Observation clean{0.0, 0.0};

    bool any_differs = false;
    for (int i = 0; i < 10 && !any_differs; ++i) {
        const rsse::Observation obs_a = noise.apply(clean, rng_a);
        const rsse::Observation obs_b = noise.apply(clean, rng_b);
        any_differs = !obs_a.isApprox(obs_b, kTol);
    }
    EXPECT_TRUE(any_differs);
}

// Each call draws fresh noise rather than repeating a cached observation.
TEST(NoiseModelTest, EachCallDrawsFreshNoise) {
    rsse::GaussianNoise noise(1.0);
    std::mt19937 rng(kSeed);
    const rsse::Observation clean{1.0, 1.0};

    const rsse::Observation first = noise.apply(clean, rng);
    const rsse::Observation second = noise.apply(clean, rng);

    EXPECT_FALSE(first.isApprox(second, kTol));
}

// The noise is unbiased: the sample mean of the errors is close to zero.
TEST(NoiseModelTest, NoiseMeanIsApproximatelyZero) {
    constexpr double kSigma = 0.5;
    rsse::GaussianNoise noise(kSigma);
    std::mt19937 rng(kSeed);
    const rsse::Observation clean{0.0, 0.0};

    std::vector<double> xs;
    std::vector<double> ys;
    xs.reserve(kSamples);
    ys.reserve(kSamples);
    for (int i = 0; i < kSamples; ++i) {
        const rsse::Observation obs = noise.apply(clean, rng);
        xs.push_back(obs[0]);
        ys.push_back(obs[1]);
    }

    // Standard error of the mean is sigma / sqrt(N); allow 4x for safety.
    const double tol = 4.0 * kSigma / std::sqrt(static_cast<double>(kSamples));
    EXPECT_LT(std::abs(mean_of(xs)), tol);
    EXPECT_LT(std::abs(mean_of(ys)), tol);
}

// The sample standard deviation of the noise matches sigma.
TEST(NoiseModelTest, NoiseStandardDeviationMatchesSigma) {
    constexpr double kSigma = 0.5;
    rsse::GaussianNoise noise(kSigma);
    std::mt19937 rng(kSeed);
    const rsse::Observation clean{0.0, 0.0};

    std::vector<double> xs;
    xs.reserve(kSamples);
    for (int i = 0; i < kSamples; ++i) {
        xs.push_back(noise.apply(clean, rng)[0]);
    }

    EXPECT_NEAR(sample_stddev(xs), kSigma, 0.1 * kSigma);
}

// The noise is isotropic: both axes scatter with the same standard deviation.
TEST(NoiseModelTest, NoiseIsIsotropicAcrossAxes) {
    constexpr double kSigma = 0.5;
    rsse::GaussianNoise noise(kSigma);
    std::mt19937 rng(kSeed);
    const rsse::Observation clean{0.0, 0.0};

    std::vector<double> xs;
    std::vector<double> ys;
    xs.reserve(kSamples);
    ys.reserve(kSamples);
    for (int i = 0; i < kSamples; ++i) {
        const rsse::Observation obs = noise.apply(clean, rng);
        xs.push_back(obs[0]);
        ys.push_back(obs[1]);
    }

    const double tol = 0.1 * kSigma;
    EXPECT_NEAR(sample_stddev(xs), kSigma, tol);
    EXPECT_NEAR(sample_stddev(ys), kSigma, tol);
}

// The per-axis errors follow a Gaussian distribution: the fraction within
// 1, 2, and 3 sigma matches the theoretical 68.27 / 95.45 / 99.73 percent.
TEST(NoiseModelTest, NoiseFollowsGaussianDistribution) {
    constexpr double kSigma = 0.5;
    rsse::GaussianNoise noise(kSigma);
    std::mt19937 rng(kSeed);
    const rsse::Observation clean{0.0, 0.0};

    int within_1 = 0;
    int within_2 = 0;
    int within_3 = 0;
    for (int i = 0; i < kSamples; ++i) {
        const double e = std::abs(noise.apply(clean, rng)[0]);
        if (e < kSigma) ++within_1;
        if (e < 2.0 * kSigma) ++within_2;
        if (e < 3.0 * kSigma) ++within_3;
    }

    const double n = static_cast<double>(kSamples);
    EXPECT_NEAR(within_1 / n, 0.6827, 0.05);
    EXPECT_NEAR(within_2 / n, 0.9545, 0.05);
    EXPECT_NEAR(within_3 / n, 0.9973, 0.05);
}

// Doubling sigma doubles the RMS error (same seed -> same standard normals).
TEST(NoiseModelTest, RmsErrorScalesLinearlyWithSigma) {
    const rsse::Observation clean{0.0, 0.0};
    rsse::GaussianNoise small_sigma(0.5);
    rsse::GaussianNoise large_sigma(1.0);
    std::mt19937 rng_small(kSeed);
    std::mt19937 rng_large(kSeed);

    double sum_sq_small = 0.0;
    double sum_sq_large = 0.0;
    for (int i = 0; i < kSamples; ++i) {
        const double e_small = small_sigma.apply(clean, rng_small)[0];
        const double e_large = large_sigma.apply(clean, rng_large)[0];
        sum_sq_small += e_small * e_small;
        sum_sq_large += e_large * e_large;
    }

    const double rms_small = std::sqrt(sum_sq_small / kSamples);
    const double rms_large = std::sqrt(sum_sq_large / kSamples);

    EXPECT_NEAR(rms_large, 2.0 * rms_small, 1e-6);
}

// The covariance is sigma^2 times the identity matrix.
TEST(NoiseModelTest, CovarianceIsSigmaSquaredIdentity) {
    constexpr double kSigma = 0.5;
    rsse::GaussianNoise noise(kSigma);

    const Eigen::Matrix2d expected = kSigma * kSigma * Eigen::Matrix2d::Identity();

    EXPECT_TRUE(noise.covariance().isApprox(expected, kTol));
}

// A negative sigma is a programming error and is rejected.
TEST(NoiseModelTest, NegativeSigmaThrows) {
    EXPECT_THROW(rsse::GaussianNoise(-0.1), std::invalid_argument);
}