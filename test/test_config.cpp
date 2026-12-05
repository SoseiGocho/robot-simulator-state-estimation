#include "robot_simulator_state_estimation/config.hpp"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <limits>
#include <string>

namespace rsse = robot_simulator_state_estimation;

namespace {

int failures = 0;

void check(bool ok, const std::string& what) {
    if (!ok) {
        std::cerr << "Test failed: " << what << '\n';
        ++failures;
    }
}

}  // namespace

int main() {
    // Full configuration: every field set explicitly.
    {
        const std::string text = R"({
  "simulator": {
    "v": 2.5,
    "w": -0.5,
    "dt": 0.05,
    "duration": 20.0,
    "seed": 7,
    "initial_state": {"x": 1.0, "y": -2.0, "theta": 1.5}
  },
  "output": {"format": "none", "path": "custom.csv"}
})";
        rsse::ExperimentConfig config;
        std::string error;
        check(rsse::parse_experiment_config_json(text, config, error),
              "full config: " + error);
        check(config.control[0] == 2.5, "full config: v");
        check(config.control[1] == -0.5, "full config: w");
        check(config.simulation.dt == 0.05, "full config: dt");
        check(config.simulation.duration == 20.0, "full config: duration");
        check(config.simulation.seed == 7u, "full config: seed");
        check(config.initial_state[0] == 1.0, "full config: initial x");
        check(config.initial_state[1] == -2.0, "full config: initial y");
        check(config.initial_state[2] == 1.5, "full config: initial theta");
        check(!config.output.write_csv, "full config: format none");
        check(config.output.path == "custom.csv", "full config: path");
    }

    // Empty object: all defaults.
    {
        rsse::ExperimentConfig config;
        std::string error;
        check(rsse::parse_experiment_config_json("{}", config, error),
              "empty object: " + error);
        check(config.control[0] == 1.0 && config.control[1] == 0.2, "defaults: control");
        check(config.simulation.dt == 0.01, "defaults: dt");
        check(config.simulation.duration == 10.0, "defaults: duration");
        check(config.simulation.seed == 42u, "defaults: seed");
        check(config.initial_state.isZero(), "defaults: initial state");
        check(config.output.write_csv, "defaults: write_csv");
        check(config.output.path == "output.csv", "defaults: path");
    }

    // Partial configuration: only simulator.dt; the rest keep defaults.
    {
        rsse::ExperimentConfig config;
        std::string error;
        check(rsse::parse_experiment_config_json(R"({"simulator": {"dt": 0.5}})", config, error),
              "partial config: " + error);
        check(config.simulation.dt == 0.5, "partial config: dt");
        check(config.control[0] == 1.0, "partial config: v default");
    }

    // Partial initial_state: missing components keep defaults.
    {
        rsse::ExperimentConfig config;
        std::string error;
        check(rsse::parse_experiment_config_json(
                  R"({"simulator": {"initial_state": {"x": 3.0}}})", config, error),
              "partial initial state: " + error);
        check(config.initial_state[0] == 3.0, "partial initial state: x");
        check(config.initial_state[1] == 0.0 && config.initial_state[2] == 0.0,
              "partial initial state: y/theta default");
    }

    // Invalid JSON text.
    {
        rsse::ExperimentConfig config;
        std::string error;
        check(!rsse::parse_experiment_config_json("{", config, error),
              "invalid JSON rejected");
        check(!error.empty(), "invalid JSON: error message set");
    }

    // Top level must be an object.
    {
        rsse::ExperimentConfig config;
        std::string error;
        check(!rsse::parse_experiment_config_json("[1, 2]", config, error),
              "array rejected");
    }

    // Unknown keys are rejected at every level.
    {
        rsse::ExperimentConfig config;
        std::string error;
        check(!rsse::parse_experiment_config_json(R"({"unknown": 1})", config, error),
              "unknown top-level key rejected");
        check(!rsse::parse_experiment_config_json(R"({"simulator": {"vvel": 1.0}})", config, error),
              "unknown simulator key rejected");
        check(!rsse::parse_experiment_config_json(
                  R"({"simulator": {"initial_state": {"z": 1.0}}})", config, error),
              "unknown initial_state key rejected");
        check(!rsse::parse_experiment_config_json(R"({"output": {"fmt": "csv"}})", config, error),
              "unknown output key rejected");
    }

    // Wrong types and invalid values are rejected.
    {
        rsse::ExperimentConfig config;
        std::string error;
        check(!rsse::parse_experiment_config_json(R"({"simulator": {"dt": "fast"}})", config, error),
              "dt as string rejected");
        check(!rsse::parse_experiment_config_json(R"({"simulator": {"seed": 42.5}})", config, error),
              "seed as float rejected");
        check(!rsse::parse_experiment_config_json(R"({"simulator": {"seed": -1}})", config, error),
              "negative seed rejected");
        check(!rsse::parse_experiment_config_json(R"({"simulator": "nope"})", config, error),
              "simulator as string rejected");
        check(!rsse::parse_experiment_config_json(R"({"output": {"format": "xml"}})", config, error),
              "invalid format rejected");
        check(!rsse::parse_experiment_config_json(R"({"output": {"path": 42}})", config, error),
              "path as number rejected");
    }

    // File loading.
    {
        rsse::ExperimentConfig config;
        std::string error;
        check(!rsse::load_experiment_config("test_config_missing_file.json", config, error),
              "missing file rejected");

        const std::string path = "test_config_tmp.json";
        {
            std::ofstream ofs(path);
            ofs << R"({"simulator": {"v": 0.5}})";
        }
        check(rsse::load_experiment_config(path, config, error), "file load: " + error);
        check(config.control[0] == 0.5, "file load: v");
        std::remove(path.c_str());
    }

    // Validation.
    {
        rsse::ExperimentConfig config;
        std::string error;
        check(rsse::validate_experiment_config(config, error), "defaults validate");

        config.simulation.dt = 0.0;
        check(!rsse::validate_experiment_config(config, error), "dt = 0 rejected");
        config.simulation.dt = -0.1;
        check(!rsse::validate_experiment_config(config, error), "negative dt rejected");
        config.simulation.dt = 0.01;

        config.simulation.duration = -1.0;
        check(!rsse::validate_experiment_config(config, error), "negative duration rejected");
        config.simulation.duration = 10.0;

        config.control[0] = std::numeric_limits<double>::quiet_NaN();
        check(!rsse::validate_experiment_config(config, error), "NaN v rejected");
    }

    if (failures != 0) {
        std::cerr << failures << " check(s) failed\n";
        return 1;
    }

    std::cout << "test_config passed\n";
    return 0;
}
