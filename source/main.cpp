#include "robot_simulator_state_estimation/csv_writer.hpp"
#include "robot_simulator_state_estimation/simulator.hpp"
#include "robot_simulator_state_estimation/type.hpp"

#include <cstddef>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <cmath>
#include <string>
#include <vector>

namespace rsse = robot_simulator_state_estimation;

namespace {

void print_usage(const char* prog) {
    std::cerr
        << "Usage: " << prog << " [options]\n"
        << "  --v <val>            linear velocity        (default 1.0)\n"
        << "  --w <val>            angular velocity       (default 0.2)\n"
        << "  --dt <val>           time step [s]          (default 0.01)\n"
        << "  --duration <val>     simulation time [s]    (default 10)\n"
        << "  --initial-x <val>    initial x [m]          (default 0)\n"
        << "  --initial-y <val>    initial y [m]          (default 0)\n"
        << "  --initial-theta <v>  initial theta [rad]    (default 0)\n"
        << "  --out <csv|none>     write CSV output       (default csv)\n"
        << "  --output <path>      output CSV path        (default output.csv)\n"
        << "  -h, --help           show this help\n";
}

}  // namespace

int main(int argc, char** argv) {
    double v = 1.0;
    double w = 0.2;
    double dt = 0.01;
    double duration = 10.0;
    double init_x = 0.0;
    double init_y = 0.0;
    double init_theta = 0.0;
    bool out_csv = true;
    std::string output_path = "output.csv";
    int parse_error = 0;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto require_value = [&](const char* name) -> double {
            if (i + 1 >= argc) {
                std::cerr << "Error: missing value for " << name << '\n';
                ++parse_error;
                return 0.0;
            }
            try {
                return std::stod(argv[i + 1]);
            } catch (const std::exception& e) {
                std::cerr << "Error: invalid number for " << name << ": '" << argv[i + 1] << "'\n";
                ++parse_error;
                return 0.0;
            }
        };
        if (arg == "--v") {
            v = require_value("--v");
        } else if (arg == "--w") {
            w = require_value("--w");
        } else if (arg == "--dt") {
            dt = require_value("--dt");
        } else if (arg == "--duration") {
            duration = require_value("--duration");
        } else if (arg == "--initial-x") {
            init_x = require_value("--initial-x");
        } else if (arg == "--initial-y") {
            init_y = require_value("--initial-y");
        } else if (arg == "--initial-theta") {
            init_theta = require_value("--initial-theta");
        } else if (arg == "--out") {
            if (i + 1 >= argc) {
                std::cerr << "Error: missing value for --out\n";
                return 1;
            }
            out_csv = (std::string(argv[++i]) == "csv");
        } else if (arg == "--output") {
            if (i + 1 >= argc) {
                std::cerr << "Error: missing value for --output\n";
                return 1;
            }
            output_path = argv[++i];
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
    if (!(dt > 0.0) || !(duration > 0.0)) {
        std::cerr << "Error: --dt and --duration must be positive.\n";
        return 1;
    }

    rsse::SimulationConfig config;
    config.dt = dt;
    config.duration = duration;

    rsse::State initial_state{init_x, init_y, init_theta};
    rsse::Simulator simulator(config, initial_state);
    rsse::Control control{v, w};

    const long n_steps = static_cast<long>(std::lround(duration / dt));
    std::vector<rsse::TrajectoryPoint> trajectory;
    trajectory.reserve(static_cast<std::size_t>(n_steps) + 1);
    trajectory.push_back({0.0, simulator.state()});
    for (long k = 1; k <= n_steps; ++k) {
        simulator.step(control);
        trajectory.push_back({k * dt, simulator.state()});
    }

    if (out_csv) {
        if (!rsse::write_csv(output_path, trajectory)) {
            return 1;
        }
    }

    std::cout << "Simulated " << n_steps << " steps (" << trajectory.size()
              << " samples). " << (out_csv ? ("Wrote " + output_path) : "No output file written")
              << '\n';
    return 0;
}
