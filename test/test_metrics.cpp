#include <cmath>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "robot_simulator_state_estimation/csv_writer.hpp"
#include "robot_simulator_state_estimation/metrics.hpp"

namespace robot_simulator_state_estimation {
namespace {

TEST(ComputeMetricsPositionDistance, ComputesEuclideanDistance) {
    const std::vector<TrajectoryPoint> trajectory = {
        TrajectoryPoint{0.0, State(0.0, 0.0, 0.0)},
    };
    const std::vector<EstimateSample> estimates = {
        EstimateSample{0.0, State(3.0, 4.0, 0.0)},
    };
    const auto samples = compute_metrics(trajectory, estimates);
    ASSERT_EQ(samples.size(), 1u);
    EXPECT_NEAR(samples[0].distance, 5.0, 1e-12);
}

TEST(ComputeMetricsThetaErrorWraps, WrapsAngularDifferenceIntoMinusPiPi) {
    constexpr double kPi = 3.14159265358979323846;
    const std::vector<TrajectoryPoint> trajectory = {
        TrajectoryPoint{0.0, State(0.0, 0.0, 0.0)},
    };
    const std::vector<EstimateSample> estimates_plus = {
        EstimateSample{0.0, State(0.0, 0.0, 1.5 * kPi)},
    };
    const auto samples_plus = compute_metrics(trajectory, estimates_plus);
    ASSERT_EQ(samples_plus.size(), 1u);
    EXPECT_NEAR(samples_plus[0].theta_error, -0.5 * kPi, 1e-12);

    const std::vector<EstimateSample> estimates_minus = {
        EstimateSample{0.0, State(0.0, 0.0, -1.5 * kPi)},
    };
    const auto samples_minus = compute_metrics(trajectory, estimates_minus);
    ASSERT_EQ(samples_minus.size(), 1u);
    EXPECT_NEAR(samples_minus[0].theta_error, 0.5 * kPi, 1e-12);
}

TEST(ComputeMetricsSizeMismatchThrows, ThrowsInvalidArgument) {
    const std::vector<TrajectoryPoint> trajectory = {
        TrajectoryPoint{0.0, State(0.0, 0.0, 0.0)},
        TrajectoryPoint{0.1, State(1.0, 0.0, 0.0)},
    };
    const std::vector<EstimateSample> estimates = {
        EstimateSample{0.0, State(0.0, 0.0, 0.0)},
    };
    EXPECT_THROW(compute_metrics(trajectory, estimates), std::invalid_argument);
}

TEST(ComputeMetricsEmpty, ReturnsEmptyResult) {
    const std::vector<TrajectoryPoint> trajectory;
    const std::vector<EstimateSample> estimates;
    std::vector<MetricSample> samples;
    EXPECT_NO_THROW(samples = compute_metrics(trajectory, estimates));
    EXPECT_TRUE(samples.empty());
}

TEST(ComputeMetricSummaryGoldenValues, MatchesGoldenValues) {
    constexpr double kPi = 3.14159265358979323846;
    const std::vector<MetricSample> samples = {
        MetricSample{0.0, 3.0, 0.5 * kPi},
        MetricSample{0.1, 4.0, -0.5 * kPi},
    };
    const auto summary = compute_metric_summary(samples);
    EXPECT_NEAR(summary.position_rmse, std::sqrt(12.5), 1e-7);  // 3.5355339
    EXPECT_NEAR(summary.theta_rmse, 0.5 * kPi, 1e-7);           // 1.5707963
}

TEST(ComputeMetricSummaryEmpty, ReturnsZeros) {
    const std::vector<MetricSample> samples;
    const auto summary = compute_metric_summary(samples);
    EXPECT_EQ(summary.position_rmse, 0.0);
    EXPECT_EQ(summary.theta_rmse, 0.0);
}

}  // namespace
}  // namespace robot_simulator_state_estimation