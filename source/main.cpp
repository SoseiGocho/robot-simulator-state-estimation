#include "robot_simulator_state_estimation/config.hpp"
#include "robot_simulator_state_estimation/csv_writer.hpp"
#include "robot_simulator_state_estimation/experiment_runner.hpp"
#include "robot_simulator_state_estimation/metrics.hpp"
#include "robot_simulator_state_estimation/type.hpp"

#include <cstdint>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace rsse = robot_simulator_state_estimation;

namespace {

void print_usage(const char* prog) {
    std::cerr
        << "Usage: " << prog << " [options]\n"
        << "  --config <path>      load settings from a JSON file\n"
        << "  --v <val>            linear velocity        (default 1.0)\n"
        << "  --w <val>            angular velocity       (default 0.2)\n"
        << "  --dt <val>           time step [s]          (default 0.01)\n"
        << "  --duration <val>     simulation time [s]    (default 10)\n"
        << "  --seed <val>         random seed            (default 42)\n"
        << "  --initial-x <val>    initial x [m]          (default 0)\n"
        << "  --initial-y <val>    initial y [m]          (default 0)\n"
        << "  --initial-theta <v>  initial theta [rad]    (default 0)\n"
        << "  --out <csv|none>     write CSV output       (default csv)\n"
        << "  --output <path>      output CSV path        (default output.csv)\n"
        << "  --process-noise <on|off>\n"
        << "                       perturb the true trajectory (default off)\n"
        << "  --process-noise-sigma-x <val>\n"
        << "                       x noise spectral density [m/sqrt(s)] (default 0.1)\n"
        << "  --process-noise-sigma-y <val>\n"
        << "                       y noise spectral density [m/sqrt(s)] (default 0.1)\n"
        << "  --process-noise-sigma-theta <val>\n"
        << "                       theta noise spectral density [rad/sqrt(s)] (default 0.1)\n"
        << "  --gps <on|off>       simulate GPS sensor    (default on)\n"
        << "  --gps-period <val>   GPS sampling period [s] (default 0.1)\n"
        << "  --gps-noise <on|off> add GPS noise          (default on)\n"
        << "  --gps-noise-type <list>\n"
        << "                       noise types joined by '+'\n"
        << "                       (gaussian, uniform, spike; default gaussian)\n"
        << "  --gps-noise-sigma <val>\n"
        << "                       gaussian std [m]       (default 0.1)\n"
        << "  --gps-noise-range <val>\n"
        << "                       uniform half-width [m] (default 0.2)\n"
        << "  --gps-noise-spike-probability <val>\n"
        << "                       spike probability      (default 0.05)\n"
        << "  --gps-noise-spike-sigma <val>\n"
        << "                       spike std [m]          (default 1.0)\n"
        << "  --gps-out <csv|none> write GPS CSV output   (default csv)\n"
        << "  --gps-output <path>  GPS CSV path           (default gps.csv)\n"
        << "  --robot-wheel-radius <val>\n"
        << "                       wheel radius [m] (default 0.05)\n"
        << "  --robot-track-width <val>\n"
        << "                       track width [m] (default 0.30)\n"
        << "  --robot-counts-per-revolution <val>\n"
        << "                       encoder resolution [counts/rev] (default 500)\n"
        << "  --encoders <on|off>  simulate wheel encoders (default on)\n"
        << "  --encoders-period <val>\n"
        << "                       encoder sampling period [s] (default 0.02)\n"
        << "  --encoders-out <csv|none>\n"
        << "                       write encoder CSV output (default csv)\n"
        << "  --encoders-output <path>\n"
        << "                       encoder CSV path       (default encoders.csv)\n"
        << "  --estimator <on|off> run state estimator    (default off)\n"
        << "  --estimator-type <ekf|kf>\n"
        << "                       estimator type         (default ekf)\n"
        << "  --estimator-q-x <val>\n"
        << "                       x process noise spectral density [m/sqrt(s)] (default 0.1)\n"
        << "  --estimator-q-y <val>\n"
        << "                       y process noise spectral density [m/sqrt(s)] (default 0.1)\n"
        << "  --estimator-q-theta <val>\n"
        << "                       theta process noise spectral density [rad/sqrt(s)] (default 0.1)\n"
        << "  --estimator-r-x <val>\n"
        << "                       x observation std [m] (default: GPS noise covariance)\n"
        << "  --estimator-r-y <val>\n"
        << "                       y observation std [m] (default: GPS noise covariance)\n"
        << "  --estimator-p0-x <val>\n"
        << "                       initial estimate std x [m] (default 1.0)\n"
        << "  --estimator-p0-y <val>\n"
        << "                       initial estimate std y [m] (default 1.0)\n"
        << "  --estimator-p0-theta <val>\n"
        << "                       initial estimate std theta [rad] (default 0.5)\n"
        << "  --estimator-out <csv|none>\n"
        << "                       write estimate CSV output (default csv)\n"
        << "  --estimator-output <path>\n"
        << "                       estimate CSV path      (default estimate.csv)\n"
        << "  --metrics-out <csv|none>\n"
        << "                       write metrics CSV output (default csv)\n"
        << "  --metrics-output <path>\n"
        << "                       metrics CSV path       (default metrics.csv)\n"
        << "  --simulator-integrator <euler|rk4|exact>\n"
        << "                       true-trajectory integrator (default exact)\n"
        << "  --estimator-integrator <euler|rk4|exact>\n"
        << "                       filter integrator         (default rk4)\n"
        << "  -h, --help           show this help\n"
        << "\nCommand-line options override values loaded from --config.\n";
}

}  // namespace

int main(int argc, char** argv) {
    std::string config_path;
    std::optional<double> opt_v;
    std::optional<double> opt_w;
    std::optional<double> opt_dt;
    std::optional<double> opt_duration;
    std::optional<std::uint32_t> opt_seed;
    std::optional<double> opt_init_x;
    std::optional<double> opt_init_y;
    std::optional<double> opt_init_theta;
    std::optional<bool> opt_out_csv;
    std::optional<std::string> opt_output_path;
    std::optional<bool> opt_process_noise_enabled;
    std::optional<double> opt_process_noise_sigma_x;
    std::optional<double> opt_process_noise_sigma_y;
    std::optional<double> opt_process_noise_sigma_theta;
    std::optional<bool> opt_gps_enabled;
    std::optional<double> opt_gps_period;
    std::optional<bool> opt_gps_noise_enabled;
    std::optional<std::vector<std::string>> opt_gps_noise_types;
    std::optional<double> opt_gps_noise_sigma;
    std::optional<double> opt_gps_noise_range;
    std::optional<double> opt_gps_noise_spike_probability;
    std::optional<double> opt_gps_noise_spike_sigma;
    std::optional<bool> opt_gps_out_csv;
    std::optional<std::string> opt_gps_output_path;
    std::optional<double> opt_robot_wheel_radius;
    std::optional<double> opt_robot_track_width;
    std::optional<double> opt_robot_counts_per_revolution;
    std::optional<bool> opt_encoders_enabled;
    std::optional<double> opt_encoders_period;
    std::optional<bool> opt_encoders_out_csv;
    std::optional<std::string> opt_encoders_output_path;
    std::optional<bool> opt_estimator_enabled;
    std::optional<std::string> opt_estimator_type;
    std::optional<double> opt_estimator_q_x;
    std::optional<double> opt_estimator_q_y;
    std::optional<double> opt_estimator_q_theta;
    std::optional<double> opt_estimator_r_x;
    std::optional<double> opt_estimator_r_y;
    std::optional<double> opt_estimator_p0_x;
    std::optional<double> opt_estimator_p0_y;
    std::optional<double> opt_estimator_p0_theta;
    std::optional<bool> opt_estimator_out_csv;
    std::optional<std::string> opt_estimator_output_path;
    std::optional<bool> opt_metrics_out_csv;
    std::optional<std::string> opt_metrics_output_path;
    std::optional<std::string> opt_simulator_integrator;
    std::optional<std::string> opt_estimator_integrator;
    int parse_error = 0;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto require_value = [&](const char* name) -> std::optional<double> {
            if (i + 1 >= argc) {
                std::cerr << "Error: missing value for " << name << '\n';
                ++parse_error;
                return std::nullopt;
            }
            const std::string text = argv[++i];  // consume the value
            try {
                return std::stod(text);
            } catch (const std::exception& e) {
                std::cerr << "Error: invalid number for " << name << ": '" << text << "'\n";
                ++parse_error;
                return std::nullopt;
            }
        };
        auto require_uint = [&](const char* name) -> std::optional<std::uint32_t> {
            if (i + 1 >= argc) {
                std::cerr << "Error: missing value for " << name << '\n';
                ++parse_error;
                return std::nullopt;
            }
            const std::string text = argv[++i];  // consume the value
            if (text.empty() || text[0] == '-') {
                std::cerr << "Error: invalid integer for " << name << ": '" << text << "'\n";
                ++parse_error;
                return std::nullopt;
            }
            try {
                const unsigned long long value = std::stoull(text);
                if (value > std::numeric_limits<std::uint32_t>::max()) {
                    throw std::out_of_range("value out of range");
                }
                return static_cast<std::uint32_t>(value);
            } catch (const std::exception& e) {
                std::cerr << "Error: invalid integer for " << name << ": '" << text << "'\n";
                ++parse_error;
                return std::nullopt;
            }
        };

        auto require_on_off = [&](const char* name) -> std::optional<bool> {
            if (i + 1 >= argc) {
                std::cerr << "Error: missing value for " << name << '\n';
                ++parse_error;
                return std::nullopt;
            }
            const std::string text = argv[++i];  // consume the value
            if (text == "on") {
                return true;
            }
            if (text == "off") {
                return false;
            }
            std::cerr << "Error: invalid value for " << name << ": '" << text
                      << "' (expected 'on' or 'off')\n";
            ++parse_error;
            return std::nullopt;
        };
        // Split a '+'-joined list of noise type names; empty entries are an error.
        auto require_type_list = [&](const char* name) -> std::optional<std::vector<std::string>> {
            if (i + 1 >= argc) {
                std::cerr << "Error: missing value for " << name << '\n';
                ++parse_error;
                return std::nullopt;
            }
            const std::string text = argv[++i];  // consume the value
            std::vector<std::string> types;
            std::istringstream stream(text);
            std::string item;
            while (std::getline(stream, item, '+')) {
                if (item.empty()) {
                    std::cerr << "Error: invalid type list for " << name << ": '" << text << "'\n";
                    ++parse_error;
                    return std::nullopt;
                }
                types.push_back(item);
            }
            return types;
        };

        if (arg == "--config") {
            if (i + 1 >= argc) {
                std::cerr << "Error: missing value for --config\n";
                ++parse_error;
            } else {
                config_path = argv[++i];
            }
        } else if (arg == "--v") {
            opt_v = require_value("--v");
        } else if (arg == "--w") {
            opt_w = require_value("--w");
        } else if (arg == "--dt") {
            opt_dt = require_value("--dt");
        } else if (arg == "--duration") {
            opt_duration = require_value("--duration");
        } else if (arg == "--seed") {
            opt_seed = require_uint("--seed");
        } else if (arg == "--initial-x") {
            opt_init_x = require_value("--initial-x");
        } else if (arg == "--initial-y") {
            opt_init_y = require_value("--initial-y");
        } else if (arg == "--initial-theta") {
            opt_init_theta = require_value("--initial-theta");
        } else if (arg == "--out") {
            if (i + 1 >= argc) {
                std::cerr << "Error: missing value for --out\n";
                ++parse_error;
            } else {
                const std::string format = argv[++i];
                if (format == "csv") {
                    opt_out_csv = true;
                } else if (format == "none") {
                    opt_out_csv = false;
                } else {
                    std::cerr << "Error: invalid format for --out: '" << format
                              << "' (expected 'csv' or 'none')\n";
                    ++parse_error;
                }
            }
        } else if (arg == "--output") {
            if (i + 1 >= argc) {
                std::cerr << "Error: missing value for --output\n";
                ++parse_error;
            } else {
                opt_output_path = argv[++i];
            }
        } else if (arg == "--process-noise") {
            opt_process_noise_enabled = require_on_off("--process-noise");
        } else if (arg == "--process-noise-sigma-x") {
            opt_process_noise_sigma_x = require_value("--process-noise-sigma-x");
        } else if (arg == "--process-noise-sigma-y") {
            opt_process_noise_sigma_y = require_value("--process-noise-sigma-y");
        } else if (arg == "--process-noise-sigma-theta") {
            opt_process_noise_sigma_theta = require_value("--process-noise-sigma-theta");
        } else if (arg == "--gps") {
            opt_gps_enabled = require_on_off("--gps");
        } else if (arg == "--gps-period") {
            opt_gps_period = require_value("--gps-period");
        } else if (arg == "--gps-noise") {
            opt_gps_noise_enabled = require_on_off("--gps-noise");
        } else if (arg == "--gps-noise-type") {
            opt_gps_noise_types = require_type_list("--gps-noise-type");
        } else if (arg == "--gps-noise-sigma") {
            opt_gps_noise_sigma = require_value("--gps-noise-sigma");
        } else if (arg == "--gps-noise-range") {
            opt_gps_noise_range = require_value("--gps-noise-range");
        } else if (arg == "--gps-noise-spike-probability") {
            opt_gps_noise_spike_probability = require_value("--gps-noise-spike-probability");
        } else if (arg == "--gps-noise-spike-sigma") {
            opt_gps_noise_spike_sigma = require_value("--gps-noise-spike-sigma");
        } else if (arg == "--gps-out") {
            if (i + 1 >= argc) {
                std::cerr << "Error: missing value for --gps-out\n";
                ++parse_error;
            } else {
                const std::string format = argv[++i];
                if (format == "csv") {
                    opt_gps_out_csv = true;
                } else if (format == "none") {
                    opt_gps_out_csv = false;
                } else {
                    std::cerr << "Error: invalid format for --gps-out: '" << format
                              << "' (expected 'csv' or 'none')\n";
                    ++parse_error;
                }
            }
        } else if (arg == "--gps-output") {
            if (i + 1 >= argc) {
                std::cerr << "Error: missing value for --gps-output\n";
                ++parse_error;
            } else {
                opt_gps_output_path = argv[++i];
            }
        } else if (arg == "--robot-wheel-radius") {
            opt_robot_wheel_radius = require_value("--robot-wheel-radius");
        } else if (arg == "--robot-track-width") {
            opt_robot_track_width = require_value("--robot-track-width");
        } else if (arg == "--robot-counts-per-revolution") {
            opt_robot_counts_per_revolution = require_value("--robot-counts-per-revolution");
        } else if (arg == "--encoders") {
            opt_encoders_enabled = require_on_off("--encoders");
        } else if (arg == "--encoders-period") {
            opt_encoders_period = require_value("--encoders-period");
        } else if (arg == "--encoders-out") {
            if (i + 1 >= argc) {
                std::cerr << "Error: missing value for --encoders-out\n";
                ++parse_error;
            } else {
                const std::string format = argv[++i];
                if (format == "csv") {
                    opt_encoders_out_csv = true;
                } else if (format == "none") {
                    opt_encoders_out_csv = false;
                } else {
                    std::cerr << "Error: invalid format for --encoders-out: '" << format
                              << "' (expected 'csv' or 'none')\n";
                    ++parse_error;
                }
            }
        } else if (arg == "--encoders-output") {
            if (i + 1 >= argc) {
                std::cerr << "Error: missing value for --encoders-output\n";
                ++parse_error;
            } else {
                opt_encoders_output_path = argv[++i];
            }
        } else if (arg == "--estimator") {
            opt_estimator_enabled = require_on_off("--estimator");
        } else if (arg == "--estimator-type") {
            if (i + 1 >= argc) {
                std::cerr << "Error: missing value for --estimator-type\n";
                ++parse_error;
            } else {
                // The value is not validated here; validate_experiment_config
                // checks estimator.type after the overrides are merged.
                opt_estimator_type = argv[++i];
            }
        } else if (arg == "--estimator-q-x") {
            opt_estimator_q_x = require_value("--estimator-q-x");
        } else if (arg == "--estimator-q-y") {
            opt_estimator_q_y = require_value("--estimator-q-y");
        } else if (arg == "--estimator-q-theta") {
            opt_estimator_q_theta = require_value("--estimator-q-theta");
        } else if (arg == "--estimator-r-x") {
            opt_estimator_r_x = require_value("--estimator-r-x");
        } else if (arg == "--estimator-r-y") {
            opt_estimator_r_y = require_value("--estimator-r-y");
        } else if (arg == "--estimator-p0-x") {
            opt_estimator_p0_x = require_value("--estimator-p0-x");
        } else if (arg == "--estimator-p0-y") {
            opt_estimator_p0_y = require_value("--estimator-p0-y");
        } else if (arg == "--estimator-p0-theta") {
            opt_estimator_p0_theta = require_value("--estimator-p0-theta");
        } else if (arg == "--estimator-out") {
            if (i + 1 >= argc) {
                std::cerr << "Error: missing value for --estimator-out\n";
                ++parse_error;
            } else {
                const std::string format = argv[++i];
                if (format == "csv") {
                    opt_estimator_out_csv = true;
                } else if (format == "none") {
                    opt_estimator_out_csv = false;
                } else {
                    std::cerr << "Error: invalid format for --estimator-out: '" << format
                              << "' (expected 'csv' or 'none')\n";
                    ++parse_error;
                }
            }
        } else if (arg == "--estimator-output") {
            if (i + 1 >= argc) {
                std::cerr << "Error: missing value for --estimator-output\n";
                ++parse_error;
            } else {
                opt_estimator_output_path = argv[++i];
            }
        } else if (arg == "--metrics-out") {
            if (i + 1 >= argc) {
                std::cerr << "Error: missing value for --metrics-out\n";
                ++parse_error;
            } else {
                const std::string format = argv[++i];
                if (format == "csv") {
                    opt_metrics_out_csv = true;
                } else if (format == "none") {
                    opt_metrics_out_csv = false;
                } else {
                    std::cerr << "Error: invalid format for --metrics-out: '" << format
                              << "' (expected 'csv' or 'none')\n";
                    ++parse_error;
                }
            }
        } else if (arg == "--metrics-output") {
            if (i + 1 >= argc) {
                std::cerr << "Error: missing value for --metrics-output\n";
                ++parse_error;
            } else {
                opt_metrics_output_path = argv[++i];
            }
        } else if (arg == "--simulator-integrator") {
            if (i + 1 >= argc) {
                std::cerr << "Error: missing value for --simulator-integrator\n";
                ++parse_error;
            } else {
                // The value is not validated here; validate_experiment_config
                // checks simulation.integrator after the overrides are merged.
                opt_simulator_integrator = argv[++i];
            }
        } else if (arg == "--estimator-integrator") {
            if (i + 1 >= argc) {
                std::cerr << "Error: missing value for --estimator-integrator\n";
                ++parse_error;
            } else {
                // The value is not validated here; validate_experiment_config
                // checks estimator.integrator after the overrides are merged.
                opt_estimator_integrator = argv[++i];
            }
        } else if (arg == "-h" || arg == "--help") {
            print_usage(argv[0]);
            return 0;
        } else {
            std::cerr << "Error: unknown argument: " << arg << '\n';
            print_usage(argv[0]);
            return 1;
        }
    }

    if (parse_error != 0) {
        return 1;
    }

    rsse::ExperimentConfig config;  // defaults; overridden by --config, then by flags
    if (!config_path.empty()) {
        std::string error;
        if (!rsse::load_experiment_config(config_path, config, error)) {
            std::cerr << "Error: " << error << '\n';
            return 1;
        }
    }

    // Command-line options override the configuration values.
    if (opt_v) {
        config.control[0] = *opt_v;
    }
    if (opt_w) {
        config.control[1] = *opt_w;
    }
    if (opt_dt) {
        config.simulation.dt = *opt_dt;
    }
    if (opt_duration) {
        config.simulation.duration = *opt_duration;
    }
    if (opt_seed) {
        config.simulation.seed = *opt_seed;
    }
    if (opt_init_x) {
        config.initial_state[0] = *opt_init_x;
    }
    if (opt_init_y) {
        config.initial_state[1] = *opt_init_y;
    }
    if (opt_init_theta) {
        config.initial_state[2] = *opt_init_theta;
    }
    if (opt_out_csv) {
        config.output.write_csv = *opt_out_csv;
    }
    if (opt_output_path) {
        config.output.path = *opt_output_path;
    }
    if (opt_gps_enabled) {
        config.sensors.gps.enabled = *opt_gps_enabled;
    }
    if (opt_gps_period) {
        config.sensors.gps.period = *opt_gps_period;
    }
    if (opt_gps_noise_enabled) {
        config.sensors.gps.noise.enabled = *opt_gps_noise_enabled;
    }
    if (opt_gps_noise_types) {
        config.sensors.gps.noise.types = *opt_gps_noise_types;
    }
    if (opt_gps_noise_sigma) {
        config.sensors.gps.noise.sigma = *opt_gps_noise_sigma;
    }
    if (opt_gps_noise_range) {
        config.sensors.gps.noise.range = *opt_gps_noise_range;
    }
    if (opt_gps_noise_spike_probability) {
        config.sensors.gps.noise.spike_probability = *opt_gps_noise_spike_probability;
    }
    if (opt_gps_noise_spike_sigma) {
        config.sensors.gps.noise.spike_sigma = *opt_gps_noise_spike_sigma;
    }
    if (opt_gps_out_csv) {
        config.sensors.gps.output.write_csv = *opt_gps_out_csv;
    }
    if (opt_gps_output_path) {
        config.sensors.gps.output.path = *opt_gps_output_path;
    }
    if (opt_robot_wheel_radius) {
        config.robot.wheel_radius = *opt_robot_wheel_radius;
    }
    if (opt_robot_track_width) {
        config.robot.track_width = *opt_robot_track_width;
    }
    if (opt_robot_counts_per_revolution) {
        config.robot.counts_per_revolution = *opt_robot_counts_per_revolution;
    }
    if (opt_encoders_enabled) {
        config.sensors.encoders.enabled = *opt_encoders_enabled;
    }
    if (opt_encoders_period) {
        config.sensors.encoders.period = *opt_encoders_period;
    }
    if (opt_encoders_out_csv) {
        config.sensors.encoders.output.write_csv = *opt_encoders_out_csv;
    }
    if (opt_encoders_output_path) {
        config.sensors.encoders.output.path = *opt_encoders_output_path;
    }
    if (opt_process_noise_enabled) {
        config.process_noise.enabled = *opt_process_noise_enabled;
    }
    if (opt_process_noise_sigma_x) {
        config.process_noise.sigma_x = *opt_process_noise_sigma_x;
    }
    if (opt_process_noise_sigma_y) {
        config.process_noise.sigma_y = *opt_process_noise_sigma_y;
    }
    if (opt_process_noise_sigma_theta) {
        config.process_noise.sigma_theta = *opt_process_noise_sigma_theta;
    }
    if (opt_estimator_enabled) {
        config.estimator.enabled = *opt_estimator_enabled;
    }
    if (opt_estimator_type) {
        config.estimator.type = *opt_estimator_type;
    }
    if (opt_estimator_q_x) {
        config.estimator.q_x = *opt_estimator_q_x;
    }
    if (opt_estimator_q_y) {
        config.estimator.q_y = *opt_estimator_q_y;
    }
    if (opt_estimator_q_theta) {
        config.estimator.q_theta = *opt_estimator_q_theta;
    }
    if (opt_estimator_r_x) {
        config.estimator.r_x = *opt_estimator_r_x;
    }
    if (opt_estimator_r_y) {
        config.estimator.r_y = *opt_estimator_r_y;
    }
    if (opt_estimator_p0_x) {
        config.estimator.p0_x = *opt_estimator_p0_x;
    }
    if (opt_estimator_p0_y) {
        config.estimator.p0_y = *opt_estimator_p0_y;
    }
    if (opt_estimator_p0_theta) {
        config.estimator.p0_theta = *opt_estimator_p0_theta;
    }
    if (opt_estimator_out_csv) {
        config.estimator.output.write_csv = *opt_estimator_out_csv;
    }
    if (opt_estimator_output_path) {
        config.estimator.output.path = *opt_estimator_output_path;
    }
    if (opt_metrics_out_csv) {
        config.metrics.write_csv = *opt_metrics_out_csv;
    }
    if (opt_metrics_output_path) {
        config.metrics.path = *opt_metrics_output_path;
    }
    if (opt_simulator_integrator) {
        config.simulation.integrator = *opt_simulator_integrator;
    }
    if (opt_estimator_integrator) {
        config.estimator.integrator = *opt_estimator_integrator;
    }

    {
        const rsse::NoiseParamGivens noise_given{opt_gps_noise_sigma.has_value(),
                                                 opt_gps_noise_range.has_value(),
                                                 opt_gps_noise_spike_probability.has_value(),
                                                 opt_gps_noise_spike_sigma.has_value()};
        std::string error;
        if (!rsse::check_noise_param_consistency(config.sensors.gps.noise, noise_given, error)) {
            std::cerr << "Error: " << error << '\n';
            return 1;
        }
    }

    {
        std::string error;
        if (!rsse::validate_experiment_config(config, error)) {
            std::cerr << "Error: " << error << '\n';
            return 1;
        }
    }

    rsse::ExperimentRunner runner(config);
    const rsse::ExperimentResult result = runner.run();
    for (const std::string& warning : result.warnings) {
        std::cerr << "Warning: " << warning << '\n';
    }

    if (config.output.write_csv) {
        if (!rsse::write_csv(config.output.path, result.trajectory)) {
            return 1;
        }
    }
    if (config.sensors.gps.enabled && config.sensors.gps.output.write_csv) {
        if (!rsse::write_observation_csv(config.sensors.gps.output.path, result.observations)) {
            return 1;
        }
    }
    if (config.sensors.encoders.enabled && config.sensors.encoders.output.write_csv) {
        if (!rsse::write_encoder_csv(config.sensors.encoders.output.path,
                                     result.encoder_observations)) {
            return 1;
        }
    }
    if (config.estimator.enabled && config.estimator.output.write_csv) {
        if (!rsse::write_estimate_csv(config.estimator.output.path, result.estimates)) {
            return 1;
        }
    }

    // Post-hoc metrics: compare the true trajectory with the state estimates.
    // Only computed when the estimator is enabled (estimates is non-empty and
    // has the same length as the trajectory).
    std::vector<rsse::MetricSample> metric_samples;
    rsse::MetricSummary metric_summary{0.0, 0.0};
    if (config.estimator.enabled) {
        // No try/catch: ExperimentRunner guarantees equal-length estimates when enabled.
        metric_samples = rsse::compute_metrics(result.trajectory, result.estimates);
        metric_summary = rsse::compute_metric_summary(metric_samples);
        if (config.metrics.write_csv) {
            if (!rsse::write_metric_csv(config.metrics.path, metric_samples)) {
                return 1;
            }
        }
    }

    const long n_steps = static_cast<long>(result.trajectory.size()) - 1;
    std::ostringstream summary;
    summary << "Simulated " << n_steps << " steps (" << result.trajectory.size()
            << " samples). "
            << (config.output.write_csv ? ("Wrote " + config.output.path)
                                        : "No output file written");
    if (config.sensors.gps.enabled) {
        summary << "; GPS: " << result.observations.size() << " observations";
        if (config.sensors.gps.output.write_csv) {
            summary << ", wrote " << config.sensors.gps.output.path;
        } else {
            summary << ", no GPS output file written";
        }
    } else {
        summary << "; GPS disabled";
    }
    if (config.sensors.encoders.enabled) {
        summary << "; Encoders: " << result.encoder_observations.size() << " samples";
        if (config.sensors.encoders.output.write_csv) {
            summary << ", wrote " << config.sensors.encoders.output.path;
        } else {
            summary << ", no encoder output file written";
        }
    } else {
        summary << "; encoders disabled";
    }
    if (config.estimator.enabled) {
        summary << "; estimator: " << result.estimates.size() << " estimates";
        if (config.estimator.output.write_csv) {
            summary << ", wrote " << config.estimator.output.path;
        } else {
            summary << ", no estimate output file written";
        }
    } else {
        summary << "; estimator disabled";
    }
    if (config.estimator.enabled) {
        summary << "; metrics: position RMSE " << std::fixed << std::setprecision(6)
                << metric_summary.position_rmse << " m, theta RMSE " << metric_summary.theta_rmse
                << " rad";
        if (config.metrics.write_csv) {
            summary << ", wrote " << config.metrics.path;
        } else {
            summary << ", no metrics output file written";
        }
    } else {
        summary << "; metrics: skipped (estimator disabled)";
    }
    std::cout << summary.str() << '\n';
    return 0;
}
