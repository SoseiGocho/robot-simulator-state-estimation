#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_CONFIG_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_CONFIG_HPP

#include <optional>
#include <string>

#include "robot_simulator_state_estimation/type.hpp"

namespace robot_simulator_state_estimation {

// Output settings for a simulation run.
struct OutputConfig {
    bool write_csv = true;
    std::string path = "output.csv";
};

// Settings for the GPS position sensor. `period` is the sampling period [s]:
// an observation is taken at the first step at or after each period boundary,
// so a period at or below `dt` observes at every step.
struct GpsSensorConfig {
    bool enabled = true;
    double period = 0.1;
    NoiseConfig noise;
    OutputConfig output{true, "gps.csv"};
};

// Robot physical parameters, used by the EncoderSensor when the encoders are
// enabled.
struct RobotConfig {
    double wheel_radius = 0.05;         // wheel radius [m]
    double track_width = 0.30;          // track width (distance between the wheels) [m]
    double counts_per_revolution = 500;  // encoder resolution [counts/rev]
};

// Settings for the wheel encoder sensor. Observations are quantized tick
// increments recovered from the true-trajectory motion. `period` is the
// sampling period [s] (0.02 = 50 Hz). Enabled by default, symmetrically to GPS.
struct EncoderSensorConfig {
    bool enabled = true;
    double period = 0.02;
    OutputConfig output{true, "encoders.csv"};
};

// All sensor settings, grouped by sensor type. More sensor types (e.g. IMU)
// will be added here as siblings of `gps`.
struct SensorsConfig {
    GpsSensorConfig gps;
    EncoderSensorConfig encoders;
};

// State estimator settings. The q_* values are continuous-time noise spectral
// densities (the same convention as ProcessNoiseConfig): the filter builds
// Q = diag(q^2 * dt) on every predict call. When odometry fusion is active
// (estimator and encoders both enabled), Q additionally includes the control
// noise G * Sigma_u * G^T derived from encoder quantization (Sigma_u is not
// configurable; it is derived from the robot parameters, the encoder period,
// and simulation.dt). The r_* values are the observation
// standard deviations; when unset, R is derived from the GPS noise model's
// covariance(). The p0_* values are the initial estimate standard deviations
// (P0 = diag(p0^2)).
struct EstimatorConfig {
    bool enabled = false;
    std::string type = "ekf";  // estimator selection: "ekf" or "kf"
    std::string integrator = "rk4";  // filter integrator: "euler", "rk4" or
                                     // "exact" ("exact" is rejected with type "kf")
    double q_x = 0.1;          // filter process noise spectral density [m/sqrt(s)] (x)
    double q_y = 0.1;          // filter process noise spectral density [m/sqrt(s)] (y)
    double q_theta = 0.1;      // filter process noise spectral density [rad/sqrt(s)]
    std::optional<double> r_x;  // observation std [m] (x); unset = GPS noise covariance()
    std::optional<double> r_y;  // observation std [m] (y); unset = GPS noise covariance()
    double p0_x = 1.0;         // initial estimate std [m] (x)
    double p0_y = 1.0;         // initial estimate std [m] (y)
    double p0_theta = 0.5;     // initial estimate std [rad]
    OutputConfig output{true, "estimate.csv"};
};

// All settings for a single experiment run.
// The JSON schema is documented next to parse_experiment_config_json().
// Note: Eigen vectors are not zero-initialized by default, so the defaults
// are given explicitly here.
struct ExperimentConfig {
    SimulationConfig simulation;                                   // dt, duration, seed
    Control control{1.0, 0.2};                                     // (v, w)
    State initial_state = State::Zero();                           // (x, y, theta)
    OutputConfig output;
    OutputConfig metrics{true, "metrics.csv"};                      // metrics output
    ProcessNoiseConfig process_noise;                              // true-trajectory noise
    RobotConfig robot;                                             // robot physical parameters
    SensorsConfig sensors;
    EstimatorConfig estimator;                                     // state estimator
};

// Parse an experiment configuration from the text of a JSON document.
//
// Schema (every field is optional; defaults match the CLI defaults):
// {
//   "simulator": {
//     "v": 1.0,               // linear velocity [m/s]
//     "w": 0.2,               // angular velocity [rad/s]
//     "dt": 0.01,             // time step [s]
//     "duration": 10.0,       // simulation time [s] (optional; default 10.0
//                             // when absent; `null` means unbounded; must be
//                             // finite and positive when set)
//     "seed": 42,             // random seed (integer in [0, 4294967295])
//     "integrator": "exact",  // true-trajectory integrator: "euler", "rk4" or "exact"
//     "initial_state": {"x": 0.0, "y": 0.0, "theta": 0.0}
//   },
//   "output": {
//     "format": "csv",        // "csv" or "none"
//     "path": "output.csv"
//   },
//   "metrics": {  // computed and written only when the estimator is enabled
//     "format": "csv",        // "csv" or "none" (write metrics.csv or not)
//     "path": "metrics.csv"
//   },
//   "process_noise": {
//     "enabled": false,    // perturb the true trajectory with process noise
//     "sigma_x": 0.1,      // noise spectral density for x [m/sqrt(s)] (must be >= 0)
//     "sigma_y": 0.1,      // noise spectral density for y [m/sqrt(s)] (must be >= 0)
//     "sigma_theta": 0.1   // noise spectral density for theta [rad/sqrt(s)] (must be >= 0)
//   },
//   "robot": {
//     "wheel_radius": 0.05,          // wheel radius [m] (must be > 0)
//     "track_width": 0.30,           // track width [m] (must be > 0)
//     "counts_per_revolution": 500   // encoder resolution [counts/rev] (must be > 0)
//   },
//   "sensors": {
//     "gps": {
//       "enabled": true,      // simulate the GPS position sensor
//       "period": 0.1,        // observation period [s] (must be > 0)
//       "noise": {
//         "enabled": true,    // add observation noise
//         "types": ["gaussian"],  // any of "gaussian", "uniform", "spike"; no duplicates
//         "sigma": 0.1,       // per-axis std [m] (gaussian; must be >= 0)
//         "range": 0.2,       // half-width [m] (uniform; must be >= 0)
//         "spike_probability": 0.05,  // per-axis spike probability (spike; in [0, 1])
//         "spike_sigma": 1.0   // spike amplitude std [m] (spike; must be >= 0)
//       },
//       "output": {
//         "format": "csv",    // "csv" or "none" (log observations or not)
//         "path": "gps.csv"
//       }
//     },
//     "encoders": {           // same shape as "gps" minus "noise"
//       "enabled": true,      // simulate the wheel encoder sensor
//       "period": 0.02,       // observation period [s] (must be > 0)
//       "output": {
//         "format": "csv",    // "csv" or "none" (log observations or not)
//         "path": "encoders.csv"
//       }
//     }
//   },
//   "estimator": {
//     "enabled": false,   // run the state estimator alongside the simulation
//     "type": "ekf",      // estimator selection: "ekf" or "kf"
//     "integrator": "rk4",  // filter integrator: "euler", "rk4" or "exact" ("exact" is rejected with type "kf")
//     // q_* are continuous-time noise spectral densities: the filter builds
//     // Q = diag(q^2 * dt) on every predict call (must be >= 0). When
//     // odometry fusion is active (estimator and encoders both enabled),
//     // Q additionally includes the control noise G * Sigma_u * G^T from
//     // encoder quantization; Sigma_u is derived from the robot
//     // parameters, the encoder period, and simulation.dt (not configurable).
//     "q_x": 0.1,         // filter process noise spectral density for x [m/sqrt(s)]
//     "q_y": 0.1,         // filter process noise spectral density for y [m/sqrt(s)]
//     "q_theta": 0.1,     // filter process noise spectral density for theta [rad/sqrt(s)]
//     // r_x / r_y are optional observation standard deviations [m] (must be
//     // >= 0). When unset, R is derived from the GPS noise model's
//     // covariance() (zero when GPS noise is disabled).
//     "r_x": 0.1,
//     "r_y": 0.1,
//     // p0_* are the initial estimate standard deviations (must be >= 0).
//     "p0_x": 1.0,
//     "p0_y": 1.0,
//     "p0_theta": 0.5,
//     "output": {
//       "format": "csv",  // "csv" or "none" (log estimates or not)
//       "path": "estimate.csv"
//     }
//   }
// }
//
// Duration semantics: `duration` is optional. When absent from the JSON the
// default 10.0 applies; `"duration": null` expresses an unbounded run
// (std::nullopt) for interactive use (ExperimentRunner::step()). CLI flags
// cannot express it. validate_experiment_config() accepts nullopt as
// unbounded; ExperimentRunner::run() requires a bounded duration and throws
// std::invalid_argument otherwise.
//
// Unknown keys are rejected at every level so that typos fail loudly.
// On failure, returns false and writes a descriptive message to `error`;
// `config` is left untouched.
bool parse_experiment_config_json(const std::string& json_text,
                                  ExperimentConfig& config,
                                  std::string& error);

// Load a configuration from the JSON file at `path`.
// On failure (missing or unreadable file, invalid JSON or schema), returns
// false and writes a descriptive message to `error`.
bool load_experiment_config(const std::string& path,
                            ExperimentConfig& config,
                            std::string& error);

// Semantic checks applied to a configuration after command-line overrides
// have been merged into it: every value must be finite, `dt` must be
// positive, and `duration` — when present — must be finite and positive
// (nullopt means unbounded and passes validation). On failure, returns false
// and writes a descriptive message to `error`.
bool validate_experiment_config(const ExperimentConfig& config,
                                std::string& error);

// Which noise parameters were explicitly provided (by a JSON key or a CLI
// flag). A parameter that was not explicitly given is never checked against
// `types`, so default values coexist with any types list.
struct NoiseParamGivens {
    bool sigma = false;
    bool range = false;
    bool spike_probability = false;
    bool spike_sigma = false;
};

// Single source of truth for the parameter–types consistency rule: a given
// parameter requires its noise type to be listed in `config.types` (sigma →
// gaussian, range → uniform, spike_probability / spike_sigma → spike).
// Returns false and writes a descriptive message to `error` on the first
// violation. Called by the JSON parser and by the CLI after overrides are
// merged; both paths share the error messages.
bool check_noise_param_consistency(const NoiseConfig& config,
                                   const NoiseParamGivens& given,
                                   std::string& error);

}

#endif
