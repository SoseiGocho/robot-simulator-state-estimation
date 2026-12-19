#include "robot_simulator_state_estimation/noise_model.hpp"
#include "robot_simulator_state_estimation/rng_streams.hpp"
#include "robot_simulator_state_estimation/type.hpp"

#include <Eigen/Dense>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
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
    rsse::GaussianNoise noise(0.0, rsse::rng_stream_names::gps_gaussian_x,
                              rsse::rng_stream_names::gps_gaussian_y);
    rsse::RngStreams streams(kSeed);
    const rsse::Observation clean{3.5, -2.25};

    const rsse::Observation obs = noise.apply(clean, streams);

    EXPECT_DOUBLE_EQ(obs[0], 3.5);
    EXPECT_DOUBLE_EQ(obs[1], -2.25);
}

// Two RngStreams with the same seed produce identical noise sequences.
TEST(NoiseModelTest, SameSeedProducesIdenticalSequence) {
    rsse::GaussianNoise noise(0.5, rsse::rng_stream_names::gps_gaussian_x,
                              rsse::rng_stream_names::gps_gaussian_y);
    rsse::RngStreams streams_a(kSeed);
    rsse::RngStreams streams_b(kSeed);
    const rsse::Observation clean{0.0, 0.0};

    for (int i = 0; i < 10; ++i) {
        const rsse::Observation obs_a = noise.apply(clean, streams_a);
        const rsse::Observation obs_b = noise.apply(clean, streams_b);
        EXPECT_TRUE(obs_a.isApprox(obs_b, kTol));
    }
}

// Different seeds produce different observations.
TEST(NoiseModelTest, DifferentSeedsProduceDifferentObservations) {
    rsse::GaussianNoise noise(1.0, rsse::rng_stream_names::gps_gaussian_x,
                              rsse::rng_stream_names::gps_gaussian_y);
    rsse::RngStreams streams_a(1u);
    rsse::RngStreams streams_b(2u);
    const rsse::Observation clean{0.0, 0.0};

    bool any_differs = false;
    for (int i = 0; i < 10 && !any_differs; ++i) {
        const rsse::Observation obs_a = noise.apply(clean, streams_a);
        const rsse::Observation obs_b = noise.apply(clean, streams_b);
        any_differs = !obs_a.isApprox(obs_b, kTol);
    }
    EXPECT_TRUE(any_differs);
}

// Each call draws fresh noise rather than repeating a cached observation.
TEST(NoiseModelTest, EachCallDrawsFreshNoise) {
    rsse::GaussianNoise noise(1.0, rsse::rng_stream_names::gps_gaussian_x,
                              rsse::rng_stream_names::gps_gaussian_y);
    rsse::RngStreams streams(kSeed);
    const rsse::Observation clean{1.0, 1.0};

    const rsse::Observation first = noise.apply(clean, streams);
    const rsse::Observation second = noise.apply(clean, streams);

    EXPECT_FALSE(first.isApprox(second, kTol));
}

// The noise is unbiased: the sample mean of the errors is close to zero.
TEST(NoiseModelTest, NoiseMeanIsApproximatelyZero) {
    constexpr double kSigma = 0.5;
    rsse::GaussianNoise noise(kSigma, rsse::rng_stream_names::gps_gaussian_x,
                              rsse::rng_stream_names::gps_gaussian_y);
    rsse::RngStreams streams(kSeed);
    const rsse::Observation clean{0.0, 0.0};

    std::vector<double> xs;
    std::vector<double> ys;
    xs.reserve(kSamples);
    ys.reserve(kSamples);
    for (int i = 0; i < kSamples; ++i) {
        const rsse::Observation obs = noise.apply(clean, streams);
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
    rsse::GaussianNoise noise(kSigma, rsse::rng_stream_names::gps_gaussian_x,
                              rsse::rng_stream_names::gps_gaussian_y);
    rsse::RngStreams streams(kSeed);
    const rsse::Observation clean{0.0, 0.0};

    std::vector<double> xs;
    xs.reserve(kSamples);
    for (int i = 0; i < kSamples; ++i) {
        xs.push_back(noise.apply(clean, streams)[0]);
    }

    EXPECT_NEAR(sample_stddev(xs), kSigma, 0.1 * kSigma);
}

// The noise is isotropic: both axes scatter with the same standard deviation.
TEST(NoiseModelTest, NoiseIsIsotropicAcrossAxes) {
    constexpr double kSigma = 0.5;
    rsse::GaussianNoise noise(kSigma, rsse::rng_stream_names::gps_gaussian_x,
                              rsse::rng_stream_names::gps_gaussian_y);
    rsse::RngStreams streams(kSeed);
    const rsse::Observation clean{0.0, 0.0};

    std::vector<double> xs;
    std::vector<double> ys;
    xs.reserve(kSamples);
    ys.reserve(kSamples);
    for (int i = 0; i < kSamples; ++i) {
        const rsse::Observation obs = noise.apply(clean, streams);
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
    rsse::GaussianNoise noise(kSigma, rsse::rng_stream_names::gps_gaussian_x,
                              rsse::rng_stream_names::gps_gaussian_y);
    rsse::RngStreams streams(kSeed);
    const rsse::Observation clean{0.0, 0.0};

    int within_1 = 0;
    int within_2 = 0;
    int within_3 = 0;
    for (int i = 0; i < kSamples; ++i) {
        const double e = std::abs(noise.apply(clean, streams)[0]);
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
    rsse::GaussianNoise small_sigma(0.5, rsse::rng_stream_names::gps_gaussian_x,
                                    rsse::rng_stream_names::gps_gaussian_y);
    rsse::GaussianNoise large_sigma(1.0, rsse::rng_stream_names::gps_gaussian_x,
                                    rsse::rng_stream_names::gps_gaussian_y);
    rsse::RngStreams streams_small(kSeed);
    rsse::RngStreams streams_large(kSeed);

    double sum_sq_small = 0.0;
    double sum_sq_large = 0.0;
    for (int i = 0; i < kSamples; ++i) {
        const double e_small = small_sigma.apply(clean, streams_small)[0];
        const double e_large = large_sigma.apply(clean, streams_large)[0];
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
    rsse::GaussianNoise noise(kSigma, rsse::rng_stream_names::gps_gaussian_x,
                              rsse::rng_stream_names::gps_gaussian_y);

    const Eigen::Matrix2d expected = kSigma * kSigma * Eigen::Matrix2d::Identity();

    EXPECT_TRUE(noise.covariance().isApprox(expected, kTol));
}

// A negative sigma is a programming error and is rejected.
TEST(NoiseModelTest, NegativeSigmaThrows) {
    EXPECT_THROW(rsse::GaussianNoise(-0.1, rsse::rng_stream_names::gps_gaussian_x,
                                     rsse::rng_stream_names::gps_gaussian_y),
                 std::invalid_argument);
}

// A NaN sigma is a programming error and is rejected.
TEST(NoiseModelTest, NanSigmaThrows) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(rsse::GaussianNoise(nan, rsse::rng_stream_names::gps_gaussian_x,
                                     rsse::rng_stream_names::gps_gaussian_y),
                 std::invalid_argument);
}

// --- UniformNoise ---

// A range of 0 leaves the observation unchanged and draws no randomness.
TEST(UniformNoiseTest, ZeroRangeReturnsCleanObservation) {
    rsse::UniformNoise noise(0.0, rsse::rng_stream_names::gps_uniform_x,
                             rsse::rng_stream_names::gps_uniform_y);
    rsse::RngStreams streams(kSeed);
    const rsse::Observation clean{3.5, -2.25};

    const rsse::Observation obs = noise.apply(clean, streams);

    EXPECT_DOUBLE_EQ(obs[0], 3.5);
    EXPECT_DOUBLE_EQ(obs[1], -2.25);
}

// Two RngStreams with the same seed produce identical noise sequences.
TEST(UniformNoiseTest, SameSeedProducesIdenticalSequence) {
    rsse::UniformNoise noise(0.5, rsse::rng_stream_names::gps_uniform_x,
                             rsse::rng_stream_names::gps_uniform_y);
    rsse::RngStreams streams_a(kSeed);
    rsse::RngStreams streams_b(kSeed);
    const rsse::Observation clean{0.0, 0.0};

    for (int i = 0; i < 10; ++i) {
        const rsse::Observation obs_a = noise.apply(clean, streams_a);
        const rsse::Observation obs_b = noise.apply(clean, streams_b);
        EXPECT_TRUE(obs_a.isApprox(obs_b, kTol));
    }
}

// The noise stays within [-range, +range] on every axis.
TEST(UniformNoiseTest, NoiseStaysWithinBounds) {
    constexpr double kRange = 0.5;
    rsse::UniformNoise noise(kRange, rsse::rng_stream_names::gps_uniform_x,
                             rsse::rng_stream_names::gps_uniform_y);
    rsse::RngStreams streams(kSeed);
    const rsse::Observation clean{0.0, 0.0};

    for (int i = 0; i < kSamples; ++i) {
        const rsse::Observation obs = noise.apply(clean, streams);
        EXPECT_GE(obs[0], -kRange);
        EXPECT_LE(obs[0], kRange);
        EXPECT_GE(obs[1], -kRange);
        EXPECT_LE(obs[1], kRange);
    }
}

// The noise is unbiased: the sample mean of the errors is close to zero.
TEST(UniformNoiseTest, NoiseMeanIsApproximatelyZero) {
    constexpr double kRange = 0.5;
    rsse::UniformNoise noise(kRange, rsse::rng_stream_names::gps_uniform_x,
                             rsse::rng_stream_names::gps_uniform_y);
    rsse::RngStreams streams(kSeed);
    const rsse::Observation clean{0.0, 0.0};

    std::vector<double> xs;
    xs.reserve(kSamples);
    for (int i = 0; i < kSamples; ++i) {
        xs.push_back(noise.apply(clean, streams)[0]);
    }

    // Standard error of the mean is std / sqrt(N); allow 4x for safety.
    const double tol = 4.0 * kRange / std::sqrt(3.0) / std::sqrt(static_cast<double>(kSamples));
    EXPECT_LT(std::abs(mean_of(xs)), tol);
}

// The sample standard deviation of the noise matches range / sqrt(3).
TEST(UniformNoiseTest, NoiseStandardDeviationMatchesTheory) {
    constexpr double kRange = 0.5;
    rsse::UniformNoise noise(kRange, rsse::rng_stream_names::gps_uniform_x,
                             rsse::rng_stream_names::gps_uniform_y);
    rsse::RngStreams streams(kSeed);
    const rsse::Observation clean{0.0, 0.0};

    std::vector<double> xs;
    xs.reserve(kSamples);
    for (int i = 0; i < kSamples; ++i) {
        xs.push_back(noise.apply(clean, streams)[0]);
    }

    const double expected_std = kRange / std::sqrt(3.0);
    EXPECT_NEAR(sample_stddev(xs), expected_std, 0.1 * expected_std);
}

// The per-axis errors follow a uniform distribution: the fraction within
// the middle half of the range is close to 0.5.
TEST(UniformNoiseTest, NoiseFollowsUniformDistribution) {
    constexpr double kRange = 0.5;
    rsse::UniformNoise noise(kRange, rsse::rng_stream_names::gps_uniform_x,
                             rsse::rng_stream_names::gps_uniform_y);
    rsse::RngStreams streams(kSeed);
    const rsse::Observation clean{0.0, 0.0};

    int within_middle_half = 0;
    for (int i = 0; i < kSamples; ++i) {
        if (std::abs(noise.apply(clean, streams)[0]) < 0.5 * kRange) {
            ++within_middle_half;
        }
    }

    EXPECT_NEAR(within_middle_half / static_cast<double>(kSamples), 0.5, 0.05);
}

// The covariance is range^2 / 3 times the identity matrix.
TEST(UniformNoiseTest, CovarianceIsRangeSquaredOverThreeIdentity) {
    constexpr double kRange = 0.5;
    rsse::UniformNoise noise(kRange, rsse::rng_stream_names::gps_uniform_x,
                             rsse::rng_stream_names::gps_uniform_y);

    const Eigen::Matrix2d expected = (kRange * kRange / 3.0) * Eigen::Matrix2d::Identity();

    EXPECT_TRUE(noise.covariance().isApprox(expected, kTol));
}

// A negative or NaN range is a programming error and is rejected.
TEST(UniformNoiseTest, InvalidRangeThrows) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(rsse::UniformNoise(-0.1, rsse::rng_stream_names::gps_uniform_x,
                                    rsse::rng_stream_names::gps_uniform_y),
                 std::invalid_argument);
    EXPECT_THROW(rsse::UniformNoise(nan, rsse::rng_stream_names::gps_uniform_x,
                                    rsse::rng_stream_names::gps_uniform_y),
                 std::invalid_argument);
}

// --- SpikeNoise ---

// p=0 leaves the observation unchanged and draws no randomness.
TEST(SpikeNoiseTest, ZeroProbabilityReturnsCleanObservation) {
    rsse::SpikeNoise noise(0.0, 2.0, rsse::rng_stream_names::gps_spike_x,
                           rsse::rng_stream_names::gps_spike_y);
    rsse::RngStreams streams_a(kSeed);
    rsse::RngStreams streams_b(kSeed);
    const rsse::Observation clean{3.5, -2.25};

    const rsse::Observation obs = noise.apply(clean, streams_a);
    EXPECT_DOUBLE_EQ(obs[0], 3.5);
    EXPECT_DOUBLE_EQ(obs[1], -2.25);
    // No randomness was consumed: the x stream still produces the same value
    // as a fresh RngStreams with the same seed.
    std::normal_distribution<double> dist_a(0.0, 1.0);
    std::normal_distribution<double> dist_b(0.0, 1.0);
    EXPECT_DOUBLE_EQ(dist_a(streams_a.stream(rsse::rng_stream_names::gps_spike_x)),
                     dist_b(streams_b.stream(rsse::rng_stream_names::gps_spike_x)));
}

// A sigma of 0 leaves the observation unchanged.
TEST(SpikeNoiseTest, ZeroSigmaReturnsCleanObservation) {
    rsse::SpikeNoise noise(0.5, 0.0, rsse::rng_stream_names::gps_spike_x,
                           rsse::rng_stream_names::gps_spike_y);
    rsse::RngStreams streams(kSeed);
    const rsse::Observation clean{3.5, -2.25};

    const rsse::Observation obs = noise.apply(clean, streams);

    EXPECT_DOUBLE_EQ(obs[0], 3.5);
    EXPECT_DOUBLE_EQ(obs[1], -2.25);
}

// Two RngStreams with the same seed produce identical noise sequences.
TEST(SpikeNoiseTest, SameSeedProducesIdenticalSequence) {
    rsse::SpikeNoise noise(0.1, 2.0, rsse::rng_stream_names::gps_spike_x,
                           rsse::rng_stream_names::gps_spike_y);
    rsse::RngStreams streams_a(kSeed);
    rsse::RngStreams streams_b(kSeed);
    const rsse::Observation clean{0.0, 0.0};

    for (int i = 0; i < 10; ++i) {
        const rsse::Observation obs_a = noise.apply(clean, streams_a);
        const rsse::Observation obs_b = noise.apply(clean, streams_b);
        EXPECT_TRUE(obs_a.isApprox(obs_b, kTol));
    }
}

// Different seeds produce different observations.
TEST(SpikeNoiseTest, DifferentSeedsProduceDifferentObservations) {
    rsse::SpikeNoise noise(0.5, 2.0, rsse::rng_stream_names::gps_spike_x,
                           rsse::rng_stream_names::gps_spike_y);
    rsse::RngStreams streams_a(1u);
    rsse::RngStreams streams_b(2u);
    const rsse::Observation clean{0.0, 0.0};

    bool any_differs = false;
    for (int i = 0; i < 10 && !any_differs; ++i) {
        const rsse::Observation obs_a = noise.apply(clean, streams_a);
        const rsse::Observation obs_b = noise.apply(clean, streams_b);
        if (!obs_a.isApprox(obs_b, kTol)) {
            any_differs = true;
        }
    }
    EXPECT_TRUE(any_differs);
}

// A sample that does not spike contributes exactly 0, so the fraction of
// non-zero errors matches the spike probability.
TEST(SpikeNoiseTest, SpikeRateMatchesProbability) {
    constexpr double kP = 0.1;
    rsse::SpikeNoise noise(kP, 2.0, rsse::rng_stream_names::gps_spike_x,
                           rsse::rng_stream_names::gps_spike_y);
    rsse::RngStreams streams(kSeed);
    const rsse::Observation clean{0.0, 0.0};

    int spiked = 0;
    for (int i = 0; i < kSamples; ++i) {
        if (noise.apply(clean, streams)[0] != 0.0) {
            ++spiked;
        }
    }

    // Standard error of the rate is sqrt(p(1-p)/N) ~ 0.003; allow 0.02.
    EXPECT_NEAR(static_cast<double>(spiked) / kSamples, kP, 0.02);
}

// The spiked samples are Gaussian: their standard deviation matches sigma.
TEST(SpikeNoiseTest, SpikedSamplesMatchSigma) {
    constexpr double kSigma = 2.0;
    rsse::SpikeNoise noise(0.5, kSigma, rsse::rng_stream_names::gps_spike_x,
                           rsse::rng_stream_names::gps_spike_y);
    rsse::RngStreams streams(kSeed);
    const rsse::Observation clean{0.0, 0.0};

    std::vector<double> errors;
    for (int i = 0; i < kSamples; ++i) {
        const rsse::Observation obs = noise.apply(clean, streams);
        if (obs[0] != 0.0) {
            errors.push_back(obs[0]);
        }
        if (obs[1] != 0.0) {
            errors.push_back(obs[1]);
        }
    }

    EXPECT_NEAR(sample_stddev(errors), kSigma, 0.1 * kSigma);
}

// The overall variance matches p * sigma^2.
TEST(SpikeNoiseTest, VarianceMatchesTheory) {
    constexpr double kP = 0.1;
    constexpr double kSigma = 2.0;
    rsse::SpikeNoise noise(kP, kSigma, rsse::rng_stream_names::gps_spike_x,
                           rsse::rng_stream_names::gps_spike_y);
    rsse::RngStreams streams(kSeed);
    const rsse::Observation clean{0.0, 0.0};

    std::vector<double> xs;
    xs.reserve(kSamples);
    for (int i = 0; i < kSamples; ++i) {
        xs.push_back(noise.apply(clean, streams)[0]);
    }

    const double sample_std = sample_stddev(xs);
    EXPECT_NEAR(sample_std * sample_std, kP * kSigma * kSigma, 0.1);
}

// With p=1 every sample spikes (is never exactly zero).
TEST(SpikeNoiseTest, AllSamplesSpikeWhenProbabilityIsOne) {
    rsse::SpikeNoise noise(1.0, 2.0, rsse::rng_stream_names::gps_spike_x,
                           rsse::rng_stream_names::gps_spike_y);
    rsse::RngStreams streams(kSeed);
    const rsse::Observation clean{0.0, 0.0};

    for (int i = 0; i < kSamples; ++i) {
        const rsse::Observation obs = noise.apply(clean, streams);
        EXPECT_NE(obs[0], 0.0);
        EXPECT_NE(obs[1], 0.0);
    }
}

// The covariance is p * sigma^2 times the identity matrix.
TEST(SpikeNoiseTest, CovarianceIsProbabilityTimesSigmaSquaredIdentity) {
    constexpr double kP = 0.1;
    constexpr double kSigma = 2.0;
    rsse::SpikeNoise noise(kP, kSigma, rsse::rng_stream_names::gps_spike_x,
                           rsse::rng_stream_names::gps_spike_y);

    const Eigen::Matrix2d expected = kP * kSigma * kSigma * Eigen::Matrix2d::Identity();

    EXPECT_TRUE(noise.covariance().isApprox(expected, kTol));
}

// A probability outside [0, 1] is a programming error and is rejected.
TEST(SpikeNoiseTest, InvalidProbabilityThrows) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(rsse::SpikeNoise(-0.1, 1.0, rsse::rng_stream_names::gps_spike_x,
                                  rsse::rng_stream_names::gps_spike_y),
                 std::invalid_argument);
    EXPECT_THROW(rsse::SpikeNoise(1.5, 1.0, rsse::rng_stream_names::gps_spike_x,
                                  rsse::rng_stream_names::gps_spike_y),
                 std::invalid_argument);
    EXPECT_THROW(rsse::SpikeNoise(nan, 1.0, rsse::rng_stream_names::gps_spike_x,
                                  rsse::rng_stream_names::gps_spike_y),
                 std::invalid_argument);
}

// A negative or NaN sigma is a programming error and is rejected.
TEST(SpikeNoiseTest, InvalidSigmaThrows) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(rsse::SpikeNoise(0.5, -0.1, rsse::rng_stream_names::gps_spike_x,
                                  rsse::rng_stream_names::gps_spike_y),
                 std::invalid_argument);
    EXPECT_THROW(rsse::SpikeNoise(0.5, nan, rsse::rng_stream_names::gps_spike_x,
                                  rsse::rng_stream_names::gps_spike_y),
                 std::invalid_argument);
}

// --- CompositeNoise ---

// The covariance is the sum of the component covariances.
TEST(CompositeNoiseTest, CovarianceIsSumOfComponents) {
    // A braced-init-list of unique_ptrs would require copying (the
    // initializer_list constructor is preferred), so the vector is filled
    // explicitly with moves.
    std::vector<std::unique_ptr<rsse::NoiseModel>> components;
    components.push_back(std::make_unique<rsse::GaussianNoise>(
        0.3, rsse::rng_stream_names::gps_gaussian_x, rsse::rng_stream_names::gps_gaussian_y));
    components.push_back(std::make_unique<rsse::UniformNoise>(
        0.6, rsse::rng_stream_names::gps_uniform_x, rsse::rng_stream_names::gps_uniform_y));
    rsse::CompositeNoise noise(std::move(components));

    const Eigen::Matrix2d expected =
        (0.3 * 0.3 + 0.6 * 0.6 / 3.0) * Eigen::Matrix2d::Identity();

    EXPECT_TRUE(noise.covariance().isApprox(expected, kTol));
}

// Applying the components in order is equivalent to applying them manually
// one after another with the same streams (each component draws from its own
// named streams).
TEST(CompositeNoiseTest, ApplyChainsComponentsInOrder) {
    const rsse::Observation clean{1.0, -1.0};
    std::vector<std::unique_ptr<rsse::NoiseModel>> components;
    components.push_back(std::make_unique<rsse::GaussianNoise>(
        0.5, rsse::rng_stream_names::gps_gaussian_x, rsse::rng_stream_names::gps_gaussian_y));
    components.push_back(std::make_unique<rsse::UniformNoise>(
        0.25, rsse::rng_stream_names::gps_uniform_x, rsse::rng_stream_names::gps_uniform_y));
    rsse::CompositeNoise composite(std::move(components));
    rsse::RngStreams streams_composite(kSeed);
    const rsse::Observation obs_composite = composite.apply(clean, streams_composite);

    rsse::GaussianNoise gaussian(0.5, rsse::rng_stream_names::gps_gaussian_x,
                                 rsse::rng_stream_names::gps_gaussian_y);
    rsse::UniformNoise uniform(0.25, rsse::rng_stream_names::gps_uniform_x,
                               rsse::rng_stream_names::gps_uniform_y);
    rsse::RngStreams streams_manual(kSeed);
    rsse::Observation obs_manual = gaussian.apply(clean, streams_manual);
    obs_manual = uniform.apply(obs_manual, streams_manual);

    EXPECT_TRUE(obs_composite.isApprox(obs_manual, kTol));
}

// Two RngStreams with the same seed produce identical composite noise.
TEST(CompositeNoiseTest, SameSeedProducesIdenticalSequence) {
    std::vector<std::unique_ptr<rsse::NoiseModel>> components_a;
    components_a.push_back(std::make_unique<rsse::GaussianNoise>(
        0.5, rsse::rng_stream_names::gps_gaussian_x, rsse::rng_stream_names::gps_gaussian_y));
    components_a.push_back(std::make_unique<rsse::UniformNoise>(
        0.25, rsse::rng_stream_names::gps_uniform_x, rsse::rng_stream_names::gps_uniform_y));
    rsse::CompositeNoise noise_a(std::move(components_a));
    std::vector<std::unique_ptr<rsse::NoiseModel>> components_b;
    components_b.push_back(std::make_unique<rsse::GaussianNoise>(
        0.5, rsse::rng_stream_names::gps_gaussian_x, rsse::rng_stream_names::gps_gaussian_y));
    components_b.push_back(std::make_unique<rsse::UniformNoise>(
        0.25, rsse::rng_stream_names::gps_uniform_x, rsse::rng_stream_names::gps_uniform_y));
    rsse::CompositeNoise noise_b(std::move(components_b));
    rsse::RngStreams streams_a(kSeed);
    rsse::RngStreams streams_b(kSeed);
    const rsse::Observation clean{0.0, 0.0};

    for (int i = 0; i < 10; ++i) {
        EXPECT_TRUE(noise_a.apply(clean, streams_a).isApprox(
                        noise_b.apply(clean, streams_b), kTol));
    }
}

// An empty component list is a programming error and is rejected.
TEST(CompositeNoiseTest, EmptyComponentsThrows) {
    EXPECT_THROW(rsse::CompositeNoise({}), std::invalid_argument);
}

// --- create_noise_model ---

// A gaussian-only config produces gaussian noise (same seed -> same output).
TEST(NoiseModelFactoryTest, GaussianOnlyMatchesGaussianNoise) {
    rsse::NoiseConfig config;
    config.types = {"gaussian"};
    config.sigma = 0.5;
    const std::unique_ptr<rsse::NoiseModel> model = rsse::create_noise_model(config);

    rsse::GaussianNoise reference(0.5, rsse::rng_stream_names::gps_gaussian_x,
                                  rsse::rng_stream_names::gps_gaussian_y);
    rsse::RngStreams streams_model(kSeed);
    rsse::RngStreams streams_reference(kSeed);
    const rsse::Observation clean{0.0, 0.0};
    EXPECT_TRUE(model->apply(clean, streams_model).isApprox(
                    reference.apply(clean, streams_reference), kTol));
}

// A uniform-only config produces uniform noise (same seed -> same output).
TEST(NoiseModelFactoryTest, UniformOnlyMatchesUniformNoise) {
    rsse::NoiseConfig config;
    config.types = {"uniform"};
    config.range = 0.25;
    const std::unique_ptr<rsse::NoiseModel> model = rsse::create_noise_model(config);

    rsse::UniformNoise reference(0.25, rsse::rng_stream_names::gps_uniform_x,
                                 rsse::rng_stream_names::gps_uniform_y);
    rsse::RngStreams streams_model(kSeed);
    rsse::RngStreams streams_reference(kSeed);
    const rsse::Observation clean{0.0, 0.0};
    EXPECT_TRUE(model->apply(clean, streams_model).isApprox(
                    reference.apply(clean, streams_reference), kTol));
}

// Combined types apply the components in listed order (gaussian first); each
// component draws from its own named streams.
TEST(NoiseModelFactoryTest, CombinedTypesApplyInListedOrder) {
    rsse::NoiseConfig config;
    config.types = {"gaussian", "uniform"};
    config.sigma = 0.5;
    config.range = 0.25;
    const std::unique_ptr<rsse::NoiseModel> model = rsse::create_noise_model(config);

    rsse::GaussianNoise gaussian(0.5, rsse::rng_stream_names::gps_gaussian_x,
                                 rsse::rng_stream_names::gps_gaussian_y);
    rsse::UniformNoise uniform(0.25, rsse::rng_stream_names::gps_uniform_x,
                               rsse::rng_stream_names::gps_uniform_y);
    rsse::RngStreams streams_model(kSeed);
    rsse::RngStreams streams_reference(kSeed);
    const rsse::Observation clean{0.0, 0.0};
    rsse::Observation expected = gaussian.apply(clean, streams_reference);
    expected = uniform.apply(expected, streams_reference);
    EXPECT_TRUE(model->apply(clean, streams_model).isApprox(expected, kTol));
}

// Each component draws from its own named streams, so the listed order no
// longer affects the noise: reversed types produce the same observation.
TEST(NoiseModelFactoryTest, OrderDoesNotAffectOutput) {
    rsse::NoiseConfig gu;
    gu.types = {"gaussian", "uniform"};
    gu.sigma = 0.5;
    gu.range = 0.25;
    rsse::NoiseConfig ug = gu;
    ug.types = {"uniform", "gaussian"};

    const std::unique_ptr<rsse::NoiseModel> model_gu = rsse::create_noise_model(gu);
    const std::unique_ptr<rsse::NoiseModel> model_ug = rsse::create_noise_model(ug);
    rsse::RngStreams streams_gu(kSeed);
    rsse::RngStreams streams_ug(kSeed);
    const rsse::Observation clean{0.0, 0.0};
    EXPECT_TRUE(model_gu->apply(clean, streams_gu).isApprox(
                    model_ug->apply(clean, streams_ug), kTol));
}

// An unknown noise type is rejected.
TEST(NoiseModelFactoryTest, UnknownTypeThrows) {
    rsse::NoiseConfig config;
    config.types = {"cauchy"};
    EXPECT_THROW(rsse::create_noise_model(config), std::invalid_argument);
}

// An empty type list is rejected.
TEST(NoiseModelFactoryTest, EmptyTypesThrows) {
    rsse::NoiseConfig config;
    config.types = {};
    EXPECT_THROW(rsse::create_noise_model(config), std::invalid_argument);
}

// Duplicate types are rejected: they would share one named stream and
// silently reintroduce the order-dependence the per-component streams remove.
TEST(NoiseModelFactoryTest, DuplicateTypesRejected) {
    rsse::NoiseConfig cfg;
    cfg.types = {"gaussian", "gaussian"};
    EXPECT_THROW(rsse::create_noise_model(cfg), std::invalid_argument);
}

// A negative parameter is rejected (propagated from the component).
TEST(NoiseModelFactoryTest, NegativeSigmaThrows) {
    rsse::NoiseConfig config;
    config.types = {"gaussian"};
    config.sigma = -0.1;
    EXPECT_THROW(rsse::create_noise_model(config), std::invalid_argument);
}

// A spike-only config produces spike noise (same seed -> same output).
TEST(NoiseModelFactoryTest, SpikeOnlyMatchesSpikeNoise) {
    rsse::NoiseConfig config;
    config.types = {"spike"};
    config.spike_probability = 0.1;
    config.spike_sigma = 2.0;
    const std::unique_ptr<rsse::NoiseModel> model = rsse::create_noise_model(config);

    rsse::SpikeNoise reference(0.1, 2.0, rsse::rng_stream_names::gps_spike_x,
                               rsse::rng_stream_names::gps_spike_y);
    rsse::RngStreams streams_model(kSeed);
    rsse::RngStreams streams_reference(kSeed);
    const rsse::Observation clean{0.0, 0.0};
    EXPECT_TRUE(model->apply(clean, streams_model).isApprox(
                    reference.apply(clean, streams_reference), kTol));
}

// Combined gaussian+spike types apply the components in listed order; each
// component draws from its own named streams.
TEST(NoiseModelFactoryTest, CombinedGaussianSpikeAppliesInListedOrder) {
    rsse::NoiseConfig config;
    config.types = {"gaussian", "spike"};
    config.sigma = 0.5;
    config.spike_probability = 0.1;
    config.spike_sigma = 2.0;
    const std::unique_ptr<rsse::NoiseModel> model = rsse::create_noise_model(config);

    rsse::GaussianNoise gaussian(0.5, rsse::rng_stream_names::gps_gaussian_x,
                                 rsse::rng_stream_names::gps_gaussian_y);
    rsse::SpikeNoise spike(0.1, 2.0, rsse::rng_stream_names::gps_spike_x,
                           rsse::rng_stream_names::gps_spike_y);
    rsse::RngStreams streams_model(kSeed);
    rsse::RngStreams streams_reference(kSeed);
    const rsse::Observation clean{0.0, 0.0};
    rsse::Observation expected = gaussian.apply(clean, streams_reference);
    expected = spike.apply(expected, streams_reference);
    EXPECT_TRUE(model->apply(clean, streams_model).isApprox(expected, kTol));
}

// The realization does not depend on the composition order: with per-component
// streams, ["gaussian","spike"] and ["spike","gaussian"] produce identical
// observations (regression: the old shared-RNG CompositeNoise made the listed
// order fix the RNG consumption order).
TEST(NoiseModelFactoryTest, CompositionOrderDoesNotAffectRealization) {
    rsse::NoiseConfig gs;
    gs.types = {"gaussian", "spike"};
    gs.sigma = 1.0;
    gs.spike_probability = 1.0;
    gs.spike_sigma = 2.0;
    rsse::NoiseConfig sg = gs;
    sg.types = {"spike", "gaussian"};

    rsse::RngStreams a(42), b(42);
    const rsse::Observation clean = rsse::Observation::Zero();
    const rsse::Observation obs_gs = rsse::create_noise_model(gs)->apply(clean, a);
    const rsse::Observation obs_sg = rsse::create_noise_model(sg)->apply(clean, b);
    EXPECT_TRUE(obs_gs.isApprox(obs_sg, 0.0));
}

// A negative spike parameter is rejected (propagated from the component).
TEST(NoiseModelFactoryTest, NegativeSpikeSigmaThrows) {
    rsse::NoiseConfig config;
    config.types = {"spike"};
    config.spike_sigma = -0.1;
    EXPECT_THROW(rsse::create_noise_model(config), std::invalid_argument);
}