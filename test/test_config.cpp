#include "robot_simulator_state_estimation/config.hpp"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <string>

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
    EXPECT_EQ(config.simulation.duration, 20.0);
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
    EXPECT_EQ(config.simulation.duration, 10.0);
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