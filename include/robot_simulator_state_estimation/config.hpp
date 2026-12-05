#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_CONFIG_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_CONFIG_HPP

#include <string>

#include "robot_simulator_state_estimation/type.hpp"

namespace robot_simulator_state_estimation {

// Output settings for a simulation run.
struct OutputConfig {
    bool write_csv = true;
    std::string path = "output.csv";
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
};

// Parse an experiment configuration from the text of a JSON document.
//
// Schema (every field is optional; defaults match the CLI defaults):
// {
//   "simulator": {
//     "v": 1.0,               // linear velocity [m/s]
//     "w": 0.2,               // angular velocity [rad/s]
//     "dt": 0.01,             // time step [s]
//     "duration": 10.0,       // simulation time [s]
//     "seed": 42,             // random seed (integer in [0, 4294967295])
//     "initial_state": {"x": 0.0, "y": 0.0, "theta": 0.0}
//   },
//   "output": {
//     "format": "csv",        // "csv" or "none"
//     "path": "output.csv"
//   }
// }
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
// have been merged into it: every value must be finite, and `dt` and
// `duration` must be positive. On failure, returns false and writes a
// descriptive message to `error`.
bool validate_experiment_config(const ExperimentConfig& config,
                                std::string& error);

}

#endif
