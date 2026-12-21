#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_METRICS_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_METRICS_HPP

#include <vector>

#include "robot_simulator_state_estimation/csv_writer.hpp"

namespace robot_simulator_state_estimation {

// Per-step comparison of the true trajectory and the state estimates.
// `trajectory` and `estimates` must have equal length with corresponding
// times (guaranteed by ExperimentRunner); throws std::invalid_argument
// otherwise. distance is the position Euclidean norm [m]; theta_error is
// the wrapped angular difference [rad].
std::vector<MetricSample> compute_metrics(const std::vector<TrajectoryPoint>& trajectory,
                                          const std::vector<EstimateSample>& estimates);

// RMSE over metric samples: position_rmse [m], theta_rmse [rad].
// Empty samples yield {0.0, 0.0}.
struct MetricSummary {
    double position_rmse;
    double theta_rmse;
};
MetricSummary compute_metric_summary(const std::vector<MetricSample>& samples);

}  // namespace robot_simulator_state_estimation

#endif