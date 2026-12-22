#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_CSV_WRITER_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_CSV_WRITER_HPP

#include <string>
#include <vector>

#include "robot_simulator_state_estimation/type.hpp"

namespace robot_simulator_state_estimation {

// A single recorded sample: the simulation time and the state (x, y, theta).
struct TrajectoryPoint {
    double time;
    State state;
};

// Serialize a trajectory to a headered CSV file with the header "time,x,y,theta".
// An existing file at `path` is overwritten.
// Returns true on success, false on failure (for example when the file cannot be opened).
bool write_csv(const std::string& path, const std::vector<TrajectoryPoint>& trajectory);

// A single recorded sensor observation: the simulation time and the observed
// (x, y) position.
struct ObservationSample {
    double time;
    Observation observation;
};

// Serialize GPS observations to a headered CSV file with the header
// "time,obs_x,obs_y". An existing file at `path` is overwritten.
// Returns true on success, false on failure (for example when the file cannot be opened).
bool write_observation_csv(const std::string& path, const std::vector<ObservationSample>& samples);

// A single recorded encoder observation: the simulation time and the observed
// wheel tick increments (ΔC_L, ΔC_R) [counts].
struct EncoderSample {
    double time;
    Observation observation;
};

// Serialize encoder observations to a headered CSV file with the header
// "time,delta_counts_left,delta_counts_right". An existing file at `path` is overwritten.
// Returns true on success, false on failure (for example when the file cannot be opened).
bool write_encoder_csv(const std::string& path, const std::vector<EncoderSample>& samples);

// A single recorded state estimate: the simulation time and the estimated
// state (x, y, theta).
struct EstimateSample {
    double time;
    State estimate;
};

// Serialize state estimates to a headered CSV file with the header
// "time,est_x,est_y,est_theta". An existing file at `path` is overwritten.
// Returns true on success, false on failure (for example when the file cannot be opened).
bool write_estimate_csv(const std::string& path, const std::vector<EstimateSample>& samples);

// A single recorded metric sample: the simulation time, the position
// Euclidean distance [m], and the wrapped theta error [rad].
struct MetricSample {
    double time;
    double distance;
    double theta_error;
};

// Serialize metrics to a headered CSV file with the header
// "time,distance,theta_error". An existing file at `path` is overwritten.
// Returns true on success, false on failure (for example when the file cannot be opened).
bool write_metric_csv(const std::string& path, const std::vector<MetricSample>& samples);

}

#endif
