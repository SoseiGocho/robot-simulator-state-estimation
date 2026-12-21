#include "robot_simulator_state_estimation/metrics.hpp"

#include <cmath>
#include <stdexcept>

#include "robot_simulator_state_estimation/angle.hpp"
#include "robot_simulator_state_estimation/type.hpp"

namespace robot_simulator_state_estimation {

std::vector<MetricSample> compute_metrics(const std::vector<TrajectoryPoint>& trajectory,
                                          const std::vector<EstimateSample>& estimates) {
    if (trajectory.size() != estimates.size()) {
        throw std::invalid_argument("trajectory and estimates must have equal length");
    }
    std::vector<MetricSample> samples;
    samples.reserve(trajectory.size());
    for (std::size_t i = 0; i < trajectory.size(); ++i) {
        MetricSample sample;
        sample.time = trajectory[i].time;
        sample.distance =
            (estimates[i].estimate.head<2>() - trajectory[i].state.head<2>()).norm();
        sample.theta_error =
            detail::normalize_angle(estimates[i].estimate[2] - trajectory[i].state[2]);
        samples.push_back(sample);
    }
    return samples;
}

MetricSummary compute_metric_summary(const std::vector<MetricSample>& samples) {
    MetricSummary summary{0.0, 0.0};
    if (samples.empty()) {
        return summary;
    }
    double sum_sq_distance = 0.0;
    double sum_sq_theta_error = 0.0;
    for (const auto& sample : samples) {
        sum_sq_distance += sample.distance * sample.distance;
        sum_sq_theta_error += sample.theta_error * sample.theta_error;
    }
    const double n = static_cast<double>(samples.size());
    summary.position_rmse = std::sqrt(sum_sq_distance / n);
    summary.theta_rmse = std::sqrt(sum_sq_theta_error / n);
    return summary;
}

}  // namespace robot_simulator_state_estimation