#include "robot_simulator_state_estimation/config.hpp"
#include "robot_simulator_state_estimation/csv_writer.hpp"
#include "robot_simulator_state_estimation/simulator.hpp"
#include "robot_simulator_state_estimation/type.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <limits>
#include <optional>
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

    {
        std::string error;
        if (!rsse::validate_experiment_config(config, error)) {
            std::cerr << "Error: " << error << '\n';
            return 1;
        }
    }

    rsse::Simulator simulator(config.simulation, config.initial_state);

    const long n_steps =
        static_cast<long>(std::lround(config.simulation.duration / config.simulation.dt));
    std::vector<rsse::TrajectoryPoint> trajectory;
    trajectory.reserve(static_cast<std::size_t>(n_steps) + 1);
    trajectory.push_back({0.0, simulator.state()});
    for (long k = 1; k <= n_steps; ++k) {
        simulator.step(config.control);
        trajectory.push_back({k * config.simulation.dt, simulator.state()});
    }

    if (config.output.write_csv) {
        if (!rsse::write_csv(config.output.path, trajectory)) {
            return 1;
        }
    }

    std::cout << "Simulated " << n_steps << " steps (" << trajectory.size()
              << " samples). "
              << (config.output.write_csv ? ("Wrote " + config.output.path)
                                          : "No output file written")
              << '\n';
    return 0;
}
