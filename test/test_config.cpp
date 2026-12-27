#include "robot_simulator_state_estimation/config.hpp"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace rsse = robot_simulator_state_estimation;

// Full configuration: every field set explicitly.
TEST(ExperimentConfigTest, FullConfiguration) {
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
    ASSERT_TRUE(rsse::parse_experiment_config_json(text, config, error)) << error;
    EXPECT_EQ(config.control[0], 2.5);
    EXPECT_EQ(config.control[1], -0.5);
    EXPECT_EQ(config.simulation.dt, 0.05);
    EXPECT_EQ(*config.simulation.duration, 20.0);
    EXPECT_EQ(config.simulation.seed, 7u);
    EXPECT_EQ(config.initial_state[0], 1.0);
    EXPECT_EQ(config.initial_state[1], -2.0);
    EXPECT_EQ(config.initial_state[2], 1.5);
    EXPECT_FALSE(config.output.write_csv);
    EXPECT_EQ(config.output.path, "custom.csv");
}

// Empty object: all defaults.
TEST(ExperimentConfigTest, EmptyObjectUsesDefaults) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json("{}", config, error)) << error;
    EXPECT_EQ(config.control[0], 1.0);
    EXPECT_EQ(config.control[1], 0.2);
    EXPECT_EQ(config.simulation.dt, 0.01);
    EXPECT_EQ(*config.simulation.duration, 10.0);
    EXPECT_EQ(config.simulation.seed, 42u);
    EXPECT_TRUE(config.initial_state.isZero());
    EXPECT_TRUE(config.output.write_csv);
    EXPECT_EQ(config.output.path, "output.csv");
}

// Partial configuration: only simulator.dt; the rest keep defaults.
TEST(ExperimentConfigTest, PartialConfiguration) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json(R"({"simulator": {"dt": 0.5}})", config, error))
        << error;
    EXPECT_EQ(config.simulation.dt, 0.5);
    EXPECT_EQ(config.control[0], 1.0);
}

// Partial initial_state: missing components keep defaults.
TEST(ExperimentConfigTest, PartialInitialState) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json(
                    R"({"simulator": {"initial_state": {"x": 3.0}}})", config, error))
        << error;
    EXPECT_EQ(config.initial_state[0], 3.0);
    EXPECT_EQ(config.initial_state[1], 0.0);
    EXPECT_EQ(config.initial_state[2], 0.0);
}

// Invalid JSON text.
TEST(ExperimentConfigTest, InvalidJsonRejected) {
    rsse::ExperimentConfig config;
    std::string error;
    EXPECT_FALSE(rsse::parse_experiment_config_json("{", config, error));
    EXPECT_FALSE(error.empty());
}

// Top level must be an object.
TEST(ExperimentConfigTest, TopLevelMustBeObject) {
    rsse::ExperimentConfig config;
    std::string error;
    EXPECT_FALSE(rsse::parse_experiment_config_json("[1, 2]", config, error));
}

// Unknown keys are rejected at every level.
TEST(ExperimentConfigTest, UnknownKeysRejected) {
    rsse::ExperimentConfig config;
    std::string error;
    EXPECT_FALSE(rsse::parse_experiment_config_json(R"({"unknown": 1})", config, error));
    EXPECT_FALSE(rsse::parse_experiment_config_json(R"({"simulator": {"vvel": 1.0}})", config, error));
    EXPECT_FALSE(rsse::parse_experiment_config_json(
                     R"({"simulator": {"initial_state": {"z": 1.0}}})", config, error));
    EXPECT_FALSE(rsse::parse_experiment_config_json(R"({"output": {"fmt": "csv"}})", config, error));
    // process_noise is a known top-level key; a typo of it is not.
    EXPECT_TRUE(rsse::parse_experiment_config_json(R"({"process_noise": {}})", config, error));
    EXPECT_FALSE(rsse::parse_experiment_config_json(R"({"process_noisee": {}})", config, error));
    // estimator is a known top-level key; a typo of it is not.
    EXPECT_TRUE(rsse::parse_experiment_config_json(R"({"estimator": {}})", config, error));
    EXPECT_FALSE(rsse::parse_experiment_config_json(R"({"estimatorr": {}})", config, error));
}

// Wrong types and invalid values are rejected.
TEST(ExperimentConfigTest, WrongTypesAndInvalidValuesRejected) {
    rsse::ExperimentConfig config;
    std::string error;
    EXPECT_FALSE(rsse::parse_experiment_config_json(R"({"simulator": {"dt": "fast"}})", config, error));
    EXPECT_FALSE(rsse::parse_experiment_config_json(R"({"simulator": {"seed": 42.5}})", config, error));
    EXPECT_FALSE(rsse::parse_experiment_config_json(R"({"simulator": {"seed": -1}})", config, error));
    EXPECT_FALSE(rsse::parse_experiment_config_json(R"({"simulator": "nope"})", config, error));
    EXPECT_FALSE(rsse::parse_experiment_config_json(R"({"output": {"format": "xml"}})", config, error));
    EXPECT_FALSE(rsse::parse_experiment_config_json(R"({"output": {"path": 42}})", config, error));
}

// The metrics section is parsed like the output section: "format" maps to
// write_csv, "path" maps to path.
TEST(ExperimentConfigTest, MetricsSection) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json(
                    R"({"metrics": {"format": "none", "path": "m.csv"}})", config, error))
        << error;
    EXPECT_FALSE(config.metrics.write_csv);
    EXPECT_EQ(config.metrics.path, "m.csv");
}

// Without a metrics key, defaults are write_csv = true, path = "metrics.csv".
TEST(ExperimentConfigTest, MetricsDefaults) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json("{}", config, error)) << error;
    EXPECT_TRUE(config.metrics.write_csv);
    EXPECT_EQ(config.metrics.path, "metrics.csv");
}

// Unknown keys inside metrics are rejected.
TEST(ExperimentConfigTest, MetricsUnknownKeyRejected) {
    rsse::ExperimentConfig config;
    std::string error;
    EXPECT_FALSE(rsse::parse_experiment_config_json(
                     R"({"metrics": {"foo": 1}})", config, error));
    // The error message names the offending key.
    EXPECT_NE(error.find("foo"), std::string::npos) << error;
}

// File loading.
TEST(ExperimentConfigTest, FileLoading) {
    rsse::ExperimentConfig config;
    std::string error;
    EXPECT_FALSE(rsse::load_experiment_config("test_config_missing_file.json", config, error));

    const std::string path = "test_config_tmp.json";
    {
        std::ofstream ofs(path);
        ofs << R"({"simulator": {"v": 0.5}})";
    }
    ASSERT_TRUE(rsse::load_experiment_config(path, config, error)) << error;
    EXPECT_EQ(config.control[0], 0.5);
    std::remove(path.c_str());
}

// Validation.
TEST(ExperimentConfigTest, Validation) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::validate_experiment_config(config, error)) << error;

    config.simulation.dt = 0.0;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.simulation.dt = -0.1;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.simulation.dt = 0.01;

    config.simulation.duration = -1.0;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.simulation.duration = 10.0;

    config.control[0] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
}

// nullopt（unbounded）は検証を通る。
TEST(ExperimentConfigTest, UnboundedDurationValidates) {
    rsse::ExperimentConfig config;
    config.simulation.duration = std::nullopt;
    std::string error;
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
}

// Sensor defaults: GPS enabled, period 0.1 s, noise enabled (gaussian with
// sigma 0.1), CSV output to gps.csv.
TEST(ExperimentConfigTest, SensorDefaults) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json("{}", config, error)) << error;
    EXPECT_TRUE(config.sensors.gps.enabled);
    EXPECT_DOUBLE_EQ(config.sensors.gps.period, 0.1);
    EXPECT_TRUE(config.sensors.gps.noise.enabled);
    EXPECT_EQ(config.sensors.gps.noise.types, (std::vector<std::string>{"gaussian"}));
    EXPECT_DOUBLE_EQ(config.sensors.gps.noise.sigma, 0.1);
    EXPECT_DOUBLE_EQ(config.sensors.gps.noise.range, 0.2);
    EXPECT_TRUE(config.sensors.gps.output.write_csv);
    EXPECT_EQ(config.sensors.gps.output.path, "gps.csv");
}

// Full sensor configuration: every field set explicitly.
TEST(ExperimentConfigTest, FullSensorConfiguration) {
    const std::string text = R"({
  "sensors": {
    "gps": {
      "enabled": false,
      "period": 0.25,
      "noise": {
        "enabled": false,
        "types": ["gaussian", "uniform"],
        "sigma": 0.3,
        "range": 0.05
      },
      "output": {"format": "none", "path": "obs.csv"}
    }
  }
})";
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json(text, config, error)) << error;
    EXPECT_FALSE(config.sensors.gps.enabled);
    EXPECT_DOUBLE_EQ(config.sensors.gps.period, 0.25);
    EXPECT_FALSE(config.sensors.gps.noise.enabled);
    EXPECT_EQ(config.sensors.gps.noise.types, (std::vector<std::string>{"gaussian", "uniform"}));
    EXPECT_DOUBLE_EQ(config.sensors.gps.noise.sigma, 0.3);
    EXPECT_DOUBLE_EQ(config.sensors.gps.noise.range, 0.05);
    EXPECT_FALSE(config.sensors.gps.output.write_csv);
    EXPECT_EQ(config.sensors.gps.output.path, "obs.csv");
}

// Partial sensor configuration: only sensors.gps.enabled; the rest keep defaults.
TEST(ExperimentConfigTest, PartialSensorConfiguration) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json(
                    R"({"sensors": {"gps": {"enabled": false}}})", config, error))
        << error;
    EXPECT_FALSE(config.sensors.gps.enabled);
    EXPECT_DOUBLE_EQ(config.sensors.gps.period, 0.1);
    EXPECT_TRUE(config.sensors.gps.noise.enabled);
}

// Partial noise configuration: only types; sigma and range keep defaults.
TEST(ExperimentConfigTest, PartialNoiseConfiguration) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json(
                    R"({"sensors": {"gps": {"noise": {"types": ["uniform"]}}}})", config, error))
        << error;
    EXPECT_EQ(config.sensors.gps.noise.types, (std::vector<std::string>{"uniform"}));
    EXPECT_DOUBLE_EQ(config.sensors.gps.noise.sigma, 0.1);
    EXPECT_DOUBLE_EQ(config.sensors.gps.noise.range, 0.2);
}

// Unknown keys are rejected in the sensor sections too.
TEST(ExperimentConfigTest, UnknownSensorKeysRejected) {
    rsse::ExperimentConfig config;
    std::string error;
    EXPECT_FALSE(rsse::parse_experiment_config_json(R"({"sensors": {"lidar": {}}})", config, error));
    EXPECT_FALSE(rsse::parse_experiment_config_json(
                     R"({"sensors": {"gps": {"nooze": true}}})", config, error));
    EXPECT_FALSE(rsse::parse_experiment_config_json(
                     R"({"sensors": {"gps": {"noise": {"typ": "gaussian"}}}})", config, error));
    EXPECT_FALSE(rsse::parse_experiment_config_json(
                     R"({"sensors": {"gps": {"noise": {"spike_prob": 0.1}}}})", config, error));
    EXPECT_FALSE(rsse::parse_experiment_config_json(
                     R"({"sensors": {"gps": {"output": {"fmt": "csv"}}}})", config, error));
}

// Wrong types in the sensor sections are rejected.
TEST(ExperimentConfigTest, WrongSensorTypesRejected) {
    rsse::ExperimentConfig config;
    std::string error;
    EXPECT_FALSE(rsse::parse_experiment_config_json(
                     R"({"sensors": {"gps": {"enabled": "yes"}}})", config, error));
    EXPECT_FALSE(rsse::parse_experiment_config_json(
                     R"({"sensors": {"gps": {"period": "fast"}}})", config, error));
    EXPECT_FALSE(rsse::parse_experiment_config_json(R"({"sensors": "nope})", config, error));
    EXPECT_FALSE(rsse::parse_experiment_config_json(
                     R"({"sensors": {"gps": "nope"}})", config, error));
    EXPECT_FALSE(rsse::parse_experiment_config_json(
                     R"({"sensors": {"gps": {"noise": 42}}})", config, error));
}

// Invalid noise type lists are rejected.
TEST(ExperimentConfigTest, InvalidNoiseTypesRejected) {
    rsse::ExperimentConfig config;
    std::string error;
    // types must be an array of strings
    EXPECT_FALSE(rsse::parse_experiment_config_json(
        R"({"sensors": {"gps": {"noise": {"types": "gaussian"}}}})", config, error));
    EXPECT_FALSE(rsse::parse_experiment_config_json(
        R"({"sensors": {"gps": {"noise": {"types": [42]}}}})", config, error));
    // unknown type names
    EXPECT_FALSE(rsse::parse_experiment_config_json(
        R"({"sensors": {"gps": {"noise": {"types": ["cauchy"]}}}})", config, error));
    // empty list
    EXPECT_FALSE(rsse::parse_experiment_config_json(
        R"({"sensors": {"gps": {"noise": {"types": []}}}})", config, error));
    // duplicates
    EXPECT_FALSE(rsse::parse_experiment_config_json(
        R"({"sensors": {"gps": {"noise": {"types": ["gaussian", "gaussian"]}}}})", config, error));
}

// Parameters belonging to a noise type that is not listed are rejected.
TEST(ExperimentConfigTest, MismatchedNoiseParamsRejected) {
    rsse::ExperimentConfig config;
    std::string error;
    // range without uniform
    EXPECT_FALSE(rsse::parse_experiment_config_json(
        R"({"sensors": {"gps": {"noise": {"types": ["gaussian"], "range": 0.1}}}})", config, error));
    // sigma without gaussian
    EXPECT_FALSE(rsse::parse_experiment_config_json(
        R"({"sensors": {"gps": {"noise": {"types": ["uniform"], "sigma": 0.1}}}})", config, error));
    // range with the default types (gaussian only)
    EXPECT_FALSE(rsse::parse_experiment_config_json(
        R"({"sensors": {"gps": {"noise": {"range": 0.1}}}})", config, error));
    // both parameters with both types listed is fine
    EXPECT_TRUE(rsse::parse_experiment_config_json(
                    R"({"sensors": {"gps": {"noise": {"types": ["gaussian", "uniform"],
                       "sigma": 0.1, "range": 0.2}}}})",
                    config, error))
        << error;
}

// --- NoiseParamConsistency ---

// The shared consistency check accepts every given parameter whose type is
// listed in types.
TEST(NoiseParamConsistencyTest, AcceptsGivensWithMatchingTypes) {
    rsse::NoiseConfig noise;
    noise.types = {"gaussian", "uniform", "spike"};
    const rsse::NoiseParamGivens given{true, true, true, true};
    std::string error;
    EXPECT_TRUE(rsse::check_noise_param_consistency(noise, given, error)) << error;
}

// Each given parameter is rejected when its type is not listed, with the
// exact parse-time error message (single source of truth).
TEST(NoiseParamConsistencyTest, RejectsMismatchedGivens) {
    rsse::NoiseConfig noise;
    std::string error;

    noise.types = {"uniform"};
    EXPECT_FALSE(rsse::check_noise_param_consistency(
        noise, rsse::NoiseParamGivens{true, false, false, false}, error));
    EXPECT_EQ(error, "field 'sigma' requires 'gaussian' in 'types'");

    noise.types = {"gaussian"};
    error.clear();
    EXPECT_FALSE(rsse::check_noise_param_consistency(
        noise, rsse::NoiseParamGivens{false, true, false, false}, error));
    EXPECT_EQ(error, "field 'range' requires 'uniform' in 'types'");

    noise.types = {"gaussian"};
    error.clear();
    EXPECT_FALSE(rsse::check_noise_param_consistency(
        noise, rsse::NoiseParamGivens{false, false, true, false}, error));
    EXPECT_EQ(error, "field 'spike_probability' requires 'spike' in 'types'");

    error.clear();
    EXPECT_FALSE(rsse::check_noise_param_consistency(
        noise, rsse::NoiseParamGivens{false, false, false, true}, error));
    EXPECT_EQ(error, "field 'spike_sigma' requires 'spike' in 'types'");
}

// Parameters that were not explicitly given are ignored even when their type
// is not listed: default values coexist with any types list.
TEST(NoiseParamConsistencyTest, IgnoresUngivenParameters) {
    rsse::NoiseConfig noise;  // defaults: sigma=0.1, range=0.2, spike 0.05/1.0
    noise.types = {"uniform"};
    const rsse::NoiseParamGivens given;  // all false
    std::string error;
    EXPECT_TRUE(rsse::check_noise_param_consistency(noise, given, error)) << error;
}

// Spike noise configuration: types lists "spike" and the parameters are read.
TEST(ExperimentConfigTest, SpikeNoiseConfiguration) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json(
                    R"({"sensors": {"gps": {"noise": {"types": ["gaussian", "spike"],
                       "sigma": 0.1, "spike_probability": 0.1, "spike_sigma": 2.0}}}})",
                    config, error))
        << error;
    EXPECT_EQ(config.sensors.gps.noise.types,
              (std::vector<std::string>{"gaussian", "spike"}));
    EXPECT_DOUBLE_EQ(config.sensors.gps.noise.sigma, 0.1);
    EXPECT_DOUBLE_EQ(config.sensors.gps.noise.spike_probability, 0.1);
    EXPECT_DOUBLE_EQ(config.sensors.gps.noise.spike_sigma, 2.0);
}

// Spike parameters are rejected when "spike" is not listed in types.
TEST(ExperimentConfigTest, SpikeParamsRequireSpikeType) {
    rsse::ExperimentConfig config;
    std::string error;
    // spike_probability without spike
    EXPECT_FALSE(rsse::parse_experiment_config_json(
        R"({"sensors": {"gps": {"noise": {"types": ["gaussian"], "spike_probability": 0.1}}}})",
        config, error));
    // spike_sigma without spike
    EXPECT_FALSE(rsse::parse_experiment_config_json(
        R"({"sensors": {"gps": {"noise": {"types": ["uniform"], "spike_sigma": 2.0}}}})",
        config, error));
    // spike_probability with the default types (gaussian only)
    EXPECT_FALSE(rsse::parse_experiment_config_json(
        R"({"sensors": {"gps": {"noise": {"spike_probability": 0.1}}}})", config, error));
    // spike alone with both parameters is fine
    EXPECT_TRUE(rsse::parse_experiment_config_json(
                    R"({"sensors": {"gps": {"noise": {"types": ["spike"],
                       "spike_probability": 0.1, "spike_sigma": 2.0}}}})",
                    config, error))
        << error;
}

// Validation: spike_probability must be finite and in [0, 1]; spike_sigma
// must be finite and >= 0. Boundary values 0.0 / 1.0 pass.
TEST(ExperimentConfigTest, SpikeValidation) {
    rsse::ExperimentConfig config;
    std::string error;
    config.sensors.gps.noise.types = {"spike"};
    config.sensors.gps.noise.spike_probability = 0.1;
    config.sensors.gps.noise.spike_sigma = 2.0;
    ASSERT_TRUE(rsse::validate_experiment_config(config, error)) << error;

    config.sensors.gps.noise.spike_probability = -0.1;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.sensors.gps.noise.spike_probability = 1.5;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.sensors.gps.noise.spike_probability = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.sensors.gps.noise.spike_probability = 0.0;
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
    config.sensors.gps.noise.spike_probability = 1.0;
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
    config.sensors.gps.noise.spike_probability = 0.1;

    config.sensors.gps.noise.spike_sigma = -0.1;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.sensors.gps.noise.spike_sigma = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.sensors.gps.noise.spike_sigma = 0.0;
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
}

// Sensor validation: period must be positive; sigma and range must be
// non-negative and finite; types must be a non-empty list of known,
// unique names.
TEST(ExperimentConfigTest, SensorValidation) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::validate_experiment_config(config, error)) << error;

    config.sensors.gps.period = 0.0;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.sensors.gps.period = -0.1;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.sensors.gps.period = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.sensors.gps.period = 0.1;

    config.sensors.gps.noise.sigma = -0.1;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.sensors.gps.noise.sigma = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.sensors.gps.noise.sigma = 0.1;

    config.sensors.gps.noise.range = -0.1;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.sensors.gps.noise.range = 0.2;

    config.sensors.gps.noise.types = {};
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.sensors.gps.noise.types = {"cauchy"};
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.sensors.gps.noise.types = {"gaussian", "gaussian"};
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.sensors.gps.noise.types = {"gaussian"};
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
}

// --- Process noise ---

// Process noise defaults to disabled with the documented sigma defaults.
TEST(ExperimentConfigTest, ProcessNoiseDefaults) {
    rsse::ExperimentConfig config;
    EXPECT_FALSE(config.process_noise.enabled);
    EXPECT_DOUBLE_EQ(config.process_noise.sigma_x, 0.1);
    EXPECT_DOUBLE_EQ(config.process_noise.sigma_y, 0.1);
    EXPECT_DOUBLE_EQ(config.process_noise.sigma_theta, 0.1);
}

// The process_noise section is parsed.
TEST(ExperimentConfigTest, ProcessNoiseConfiguration) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json(
                    R"({"process_noise": {"enabled": true, "sigma_x": 0.02,
                       "sigma_y": 0.03, "sigma_theta": 0.05}})",
                    config, error))
        << error;
    EXPECT_TRUE(config.process_noise.enabled);
    EXPECT_DOUBLE_EQ(config.process_noise.sigma_x, 0.02);
    EXPECT_DOUBLE_EQ(config.process_noise.sigma_y, 0.03);
    EXPECT_DOUBLE_EQ(config.process_noise.sigma_theta, 0.05);
}

// Unknown keys inside process_noise are rejected.
TEST(ExperimentConfigTest, ProcessNoiseUnknownKeyRejected) {
    rsse::ExperimentConfig config;
    std::string error;
    EXPECT_FALSE(rsse::parse_experiment_config_json(
                     R"({"process_noise": {"sigma_z": 0.1}})", config, error));
}

// Validation: sigmas must be finite and >= 0; 0.0 is accepted.
TEST(ExperimentConfigTest, ProcessNoiseValidation) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::validate_experiment_config(config, error)) << error;

    const double nan = std::numeric_limits<double>::quiet_NaN();

    config.process_noise.sigma_x = -0.1;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.process_noise.sigma_x = nan;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.process_noise.sigma_x = 0.0;
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
    config.process_noise.sigma_x = 0.1;

    config.process_noise.sigma_y = -0.1;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.process_noise.sigma_y = nan;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.process_noise.sigma_y = 0.0;
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
    config.process_noise.sigma_y = 0.1;

    config.process_noise.sigma_theta = -0.1;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.process_noise.sigma_theta = nan;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.process_noise.sigma_theta = 0.0;
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
}

// --- Estimator ---

// Estimator defaults to disabled; q/p0 defaults are documented; r is unset
// (derived from the GPS noise model).
TEST(ExperimentConfigTest, EstimatorDefaults) {
    rsse::ExperimentConfig config;
    EXPECT_FALSE(config.estimator.enabled);
    EXPECT_DOUBLE_EQ(config.estimator.q_x, 0.1);
    EXPECT_DOUBLE_EQ(config.estimator.q_y, 0.1);
    EXPECT_DOUBLE_EQ(config.estimator.q_theta, 0.1);
    EXPECT_DOUBLE_EQ(config.estimator.p0_x, 1.0);
    EXPECT_DOUBLE_EQ(config.estimator.p0_y, 1.0);
    EXPECT_DOUBLE_EQ(config.estimator.p0_theta, 0.5);
    EXPECT_FALSE(config.estimator.r_x.has_value());
    EXPECT_FALSE(config.estimator.r_y.has_value());
    EXPECT_TRUE(config.estimator.output.write_csv);
    EXPECT_EQ(config.estimator.output.path, "estimate.csv");
}

// The estimator section is parsed, including its nested output.
TEST(ExperimentConfigTest, EstimatorConfiguration) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json(
                    R"({"estimator": {"enabled": true, "q_x": 0.02, "q_y": 0.02,
                       "q_theta": 0.03, "r_x": 0.5, "r_y": 0.5,
                       "p0_x": 2.0, "p0_y": 2.0, "p0_theta": 1.0,
                       "output": {"format": "csv", "path": "est.csv"}}})",
                    config, error))
        << error;
    EXPECT_TRUE(config.estimator.enabled);
    EXPECT_DOUBLE_EQ(config.estimator.q_x, 0.02);
    EXPECT_DOUBLE_EQ(config.estimator.q_y, 0.02);
    EXPECT_DOUBLE_EQ(config.estimator.q_theta, 0.03);
    EXPECT_DOUBLE_EQ(config.estimator.p0_theta, 1.0);
    ASSERT_TRUE(config.estimator.r_x.has_value());
    EXPECT_DOUBLE_EQ(*config.estimator.r_x, 0.5);
    ASSERT_TRUE(config.estimator.r_y.has_value());
    EXPECT_DOUBLE_EQ(*config.estimator.r_y, 0.5);
    EXPECT_TRUE(config.estimator.output.write_csv);
    EXPECT_EQ(config.estimator.output.path, "est.csv");
}

// Unknown keys inside estimator are rejected; output format is validated.
TEST(ExperimentConfigTest, EstimatorUnknownKeyRejected) {
    rsse::ExperimentConfig config;
    std::string error;
    EXPECT_FALSE(rsse::parse_experiment_config_json(
                     R"({"estimator": {"q_z": 0.1}})", config, error));
    EXPECT_FALSE(rsse::parse_experiment_config_json(
                     R"({"estimator": {"output": {"fmt": "csv"}}})", config, error));
    // "type" is a known key.
    EXPECT_TRUE(rsse::parse_experiment_config_json(
                     R"({"estimator": {"type": "kf"}})", config, error));
}

// Estimator type defaults to "ekf".
TEST(ExperimentConfigTest, EstimatorTypeDefaultsToEkf) {
    rsse::ExperimentConfig config;
    EXPECT_EQ(config.estimator.type, "ekf");
}

// estimator.type is parsed and accepts "kf".
TEST(ExperimentConfigTest, EstimatorTypeParsed) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json(
                    R"({"estimator": {"type": "kf"}})", config, error))
        << error;
    EXPECT_EQ(config.estimator.type, "kf");
}

// Validation: estimator.type must be "ekf" or "kf".
TEST(ExperimentConfigTest, EstimatorTypeValidation) {
    rsse::ExperimentConfig config;
    std::string error;
    config.estimator.type = "ekf";
    ASSERT_TRUE(rsse::validate_experiment_config(config, error)) << error;
    config.estimator.type = "kf";
    ASSERT_TRUE(rsse::validate_experiment_config(config, error)) << error;
    config.estimator.type = "unkalman";
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    // The error message names the offending field.
    EXPECT_NE(error.find("estimator.type"), std::string::npos) << error;
}

// Validation: q_* and p0_* must be finite and >= 0; r_* (when present) too.
TEST(ExperimentConfigTest, EstimatorValidation) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::validate_experiment_config(config, error)) << error;

    const double nan = std::numeric_limits<double>::quiet_NaN();

    config.estimator.q_x = -0.1;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.estimator.q_x = nan;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.estimator.q_x = 0.0;
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
    config.estimator.q_x = 0.1;

    config.estimator.q_y = -0.1;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.estimator.q_y = nan;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.estimator.q_y = 0.0;
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
    config.estimator.q_y = 0.1;

    config.estimator.q_theta = -0.1;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.estimator.q_theta = nan;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.estimator.q_theta = 0.0;
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
    config.estimator.q_theta = 0.1;

    config.estimator.p0_x = -0.1;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.estimator.p0_x = nan;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.estimator.p0_x = 0.0;
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
    config.estimator.p0_x = 1.0;

    config.estimator.p0_y = -0.1;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.estimator.p0_y = nan;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.estimator.p0_y = 0.0;
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
    config.estimator.p0_y = 1.0;

    config.estimator.p0_theta = -0.1;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.estimator.p0_theta = nan;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.estimator.p0_theta = 0.0;
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
    config.estimator.p0_theta = 0.5;

    // r_* is optional: unset passes (R is derived from the GPS noise model);
    // when present it must be finite and >= 0.
    config.estimator.r_x = -1.0;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.estimator.r_x = nan;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.estimator.r_x = 0.0;
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
    config.estimator.r_x = std::nullopt;
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;

    config.estimator.r_y = -1.0;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.estimator.r_y = 0.5;
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
    config.estimator.r_y = std::nullopt;
}

// Integrator defaults: simulator "exact", estimator "rk4".
TEST(ExperimentConfigTest, IntegratorDefaults) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json("{}", config, error)) << error;
    EXPECT_EQ(config.simulation.integrator, "exact");
    EXPECT_EQ(config.estimator.integrator, "rk4");
}

// The integrator key is parsed in both sections.
TEST(ExperimentConfigTest, IntegratorParsed) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json(
                    R"({"simulator": {"integrator": "euler"},
                       "estimator": {"integrator": "exact"}})",
                    config, error))
        << error;
    EXPECT_EQ(config.simulation.integrator, "euler");
    EXPECT_EQ(config.estimator.integrator, "exact");
}

// Unknown keys and wrong types around the integrator fields are rejected.
TEST(ExperimentConfigTest, IntegratorUnknownKeyAndTypeRejected) {
    rsse::ExperimentConfig config;
    std::string error;
    EXPECT_FALSE(rsse::parse_experiment_config_json(
                     R"({"simulator": {"integrators": "euler"}})", config, error));
    EXPECT_FALSE(rsse::parse_experiment_config_json(
                     R"({"simulator": {"integrator": 42}})", config, error));
    EXPECT_FALSE(rsse::parse_experiment_config_json(
                     R"({"estimator": {"integrator": 42}})", config, error));
}

// Validation: values must be euler/rk4/exact; kf+exact is rejected;
// ekf+exact and kf+euler/rk4 are accepted.
TEST(ExperimentConfigTest, IntegratorValidation) {
    rsse::ExperimentConfig config;
    std::string error;

    config.simulation.integrator = "midpoint";
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    EXPECT_NE(error.find("simulator.integrator"), std::string::npos) << error;
    config.simulation.integrator = "exact";

    config.estimator.integrator = "midpoint";
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    EXPECT_NE(error.find("estimator.integrator"), std::string::npos) << error;
    config.estimator.integrator = "rk4";

    // kf + exact is rejected: ExactIntegrator is unicycle-only and has no
    // theta = 0 linearization.
    config.estimator.type = "kf";
    config.estimator.integrator = "exact";
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    EXPECT_NE(error.find("estimator.integrator"), std::string::npos) << error;

    // ekf + exact is allowed (deliberate precision-degradation experiment).
    config.estimator.type = "ekf";
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
    // kf + euler / rk4 are allowed.
    config.estimator.type = "kf";
    config.estimator.integrator = "euler";
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
    config.estimator.integrator = "rk4";
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
}

// --- Robot / encoder sensor configuration ---

// Robot section absent: defaults are used.
TEST(ExperimentConfigTest, RobotDefaultsWhenSectionAbsent) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json("{}", config, error)) << error;
    EXPECT_DOUBLE_EQ(config.robot.wheel_radius, 0.05);
    EXPECT_DOUBLE_EQ(config.robot.track_width, 0.30);
    EXPECT_DOUBLE_EQ(config.robot.counts_per_revolution, 500);
}

// Encoder section absent: enabled by default at 50 Hz, like GPS.
TEST(ExperimentConfigTest, EncoderSensorDefaultsWhenSectionAbsent) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json("{}", config, error)) << error;
    EXPECT_TRUE(config.sensors.encoders.enabled);
    EXPECT_DOUBLE_EQ(config.sensors.encoders.period, 0.02);
    EXPECT_TRUE(config.sensors.encoders.output.write_csv);
    EXPECT_EQ(config.sensors.encoders.output.path, "encoders.csv");
}

// An explicit robot + encoder section parses every field.
TEST(ExperimentConfigTest, ParsesExplicitRobotAndEncoderSection) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json(
        R"({"robot": {"wheel_radius": 0.1, "track_width": 0.4, "counts_per_revolution": 1000},
            "sensors": {"encoders": {"enabled": false, "period": 0.05,
               "output": {"format": "none", "path": "enc.csv"}}}})", config, error)) << error;
    EXPECT_DOUBLE_EQ(config.robot.wheel_radius, 0.1);
    EXPECT_DOUBLE_EQ(config.robot.track_width, 0.4);
    EXPECT_DOUBLE_EQ(config.robot.counts_per_revolution, 1000);
    EXPECT_FALSE(config.sensors.encoders.enabled);
    EXPECT_DOUBLE_EQ(config.sensors.encoders.period, 0.05);
    EXPECT_FALSE(config.sensors.encoders.output.write_csv);
    EXPECT_EQ(config.sensors.encoders.output.path, "enc.csv");
}

// Unknown keys are rejected in both sections.
TEST(ExperimentConfigTest, RejectsUnknownRobotAndEncoderKeys) {
    rsse::ExperimentConfig config;
    std::string error;
    EXPECT_FALSE(rsse::parse_experiment_config_json(
        R"({"robot": {"wheal_radius": 0.1}})", config, error));
    EXPECT_FALSE(rsse::parse_experiment_config_json(
        R"({"sensors": {"encoders": {"nooze": true}}})", config, error));
}

// validate_experiment_config rejects non-positive robot params and encoder period.
TEST(ExperimentConfigTest, ValidatesRobotAndEncoderSettings) {
    rsse::ExperimentConfig config;
    std::string error;
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;  // defaults valid
    config.robot.wheel_radius = 0.0;  // must be > 0
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.robot.wheel_radius = 0.05;
    config.robot.counts_per_revolution = -1.0;  // must be > 0
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.robot.counts_per_revolution = 500;
    config.sensors.encoders.period = 0.0;  // must be > 0
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.sensors.encoders.period = 0.02;
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
}

TEST(ConfigJson, NullDurationMeansUnbounded) {
    const std::string json = R"({
        "simulator": { "dt": 0.05, "duration": null, "seed": 42 }
    })";
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json(json, config, error)) << error;
    EXPECT_FALSE(config.simulation.duration.has_value());
}

TEST(ConfigJson, NonNumericDurationRejected) {
    const std::string json = R"({
        "simulator": { "dt": 0.05, "duration": "ten", "seed": 42 }
    })";
    rsse::ExperimentConfig config;
    std::string error;
    EXPECT_FALSE(rsse::parse_experiment_config_json(json, config, error));
    EXPECT_NE(error.find("duration"), std::string::npos);
    EXPECT_NE(error.find("must be a number"), std::string::npos);
}

TEST(ConfigJson, AbsentDurationKeepsDefault) {
    const std::string json = R"({
        "simulator": { "dt": 0.05, "seed": 42 }
    })";
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json(json, config, error)) << error;
    ASSERT_TRUE(config.simulation.duration.has_value());
    EXPECT_DOUBLE_EQ(*config.simulation.duration, 10.0);
}