#include "robot_simulator_state_estimation/config.hpp"
#include "robot_simulator_state_estimation/csv_writer.hpp"
#include "robot_simulator_state_estimation/gps_sensor.hpp"
#include "robot_simulator_state_estimation/noise_model.hpp"
#include "robot_simulator_state_estimation/noisy_simulator.hpp"
#include "robot_simulator_state_estimation/observation_schedule.hpp"
#include "robot_simulator_state_estimation/process_noise.hpp"
#include "robot_simulator_state_estimation/simulator.hpp"
#include "robot_simulator_state_estimation/state_estimator.hpp"
#include "robot_simulator_state_estimation/state_estimator_factory.hpp"
#include "robot_simulator_state_estimation/type.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <random>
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

    // Process noise perturbs the true trajectory with feedback (the
    // perturbed state is the starting point of the next step). It gets its
    // own RNG instance, separate from the GPS observation-noise RNG.
    std::unique_ptr<rsse::ProcessNoiseModel> process_noise;
    if (config.process_noise.enabled) {
        process_noise = rsse::create_process_noise_model(config.process_noise);
    }
    std::mt19937 process_rng(config.simulation.seed);
    rsse::NoisySimulator noisy_sim(config.simulation, config.initial_state,
                                   std::move(process_noise), process_rng);

    // GPS sensor machinery: the schedule decides when to observe, the sensor
    // produces the clean observation, and the noise model perturbs it. The
    // RNG is seeded from the experiment seed so runs are reproducible.
    std::unique_ptr<rsse::ObservationSchedule> gps_schedule;
    std::unique_ptr<rsse::NoiseModel> gps_noise;
    std::mt19937 gps_rng(config.simulation.seed);
    rsse::GpsSensor gps_sensor;
    if (config.sensors.gps.enabled) {
        gps_schedule = std::make_unique<rsse::ObservationSchedule>(config.sensors.gps.period);
        if (config.sensors.gps.noise.enabled) {
            gps_noise = rsse::create_noise_model(config.sensors.gps.noise);
        }
    }

    // State estimator: runs alongside the simulation when enabled; the
    // factory selects EKF or KF by estimator.type. The filter builds
    // Q = diag(q^2 * dt) itself on every predict call from the spectral
    // density; P0 holds the initial estimate variances (both derived by the
    // factory). R comes from the explicit r_x / r_y settings when both are
    // given, otherwise from the GPS noise model (zero when GPS noise is
    // disabled).
    std::unique_ptr<rsse::StateEstimator> estimator;
    if (config.estimator.enabled) {
        if (config.estimator.r_x.has_value() != config.estimator.r_y.has_value()) {
            std::cerr << "Warning: only one of estimator.r_x / estimator.r_y is set; "
                         "R is derived from the GPS noise covariance instead.\n";
        }
        Eigen::Matrix2d R;
        if (config.estimator.r_x.has_value() && config.estimator.r_y.has_value()) {
            R = Eigen::Matrix2d::Zero();
            R(0, 0) = *config.estimator.r_x * *config.estimator.r_x;
            R(1, 1) = *config.estimator.r_y * *config.estimator.r_y;
        } else {
            R = gps_noise ? gps_noise->covariance() : Eigen::Matrix2d::Zero();
        }
        estimator = rsse::create_state_estimator(config.estimator, config.initial_state, R);
    }

    std::vector<rsse::TrajectoryPoint> trajectory;
    std::vector<rsse::ObservationSample> observations;
    std::vector<rsse::EstimateSample> estimates;
    const long n_steps =
        static_cast<long>(std::lround(config.simulation.duration / config.simulation.dt));
    trajectory.reserve(static_cast<std::size_t>(n_steps) + 1);
    if (estimator) {
        estimates.reserve(static_cast<std::size_t>(n_steps) + 1);
    }

    // Compute an observation at the current (perturbed) simulator state (with
    // noise if configured). Called at t = 0 and whenever the schedule says due;
    // the result feeds both the observation log and the estimator update.
    auto compute_observation = [&]() -> rsse::Observation {
        rsse::Observation obs = gps_sensor.observe(noisy_sim.state());
        if (gps_noise) {
            obs = gps_noise->apply(obs, gps_rng);
        }
        return obs;
    };

    trajectory.push_back({0.0, noisy_sim.state()});
    if (gps_schedule && gps_schedule->due(0.0)) {
        const rsse::Observation obs = compute_observation();
        observations.push_back({0.0, obs});
        if (estimator) {
            estimator->update(obs);
        }
    }
    if (estimator) {
        estimates.push_back({0.0, estimator->state()});
    }
    for (long k = 1; k <= n_steps; ++k) {
        if (estimator) {
            estimator->predict(config.control, config.simulation.dt);
        }
        noisy_sim.step(config.control);
        const double time = k * config.simulation.dt;
        trajectory.push_back({time, noisy_sim.state()});
        if (gps_schedule && gps_schedule->due(time)) {
            const rsse::Observation obs = compute_observation();
            observations.push_back({time, obs});
            if (estimator) {
                estimator->update(obs);
            }
        }
        if (estimator) {
            estimates.push_back({time, estimator->state()});
        }
    }

    if (config.output.write_csv) {
        if (!rsse::write_csv(config.output.path, trajectory)) {
            return 1;
        }
    }
    if (gps_schedule && config.sensors.gps.output.write_csv) {
        if (!rsse::write_observation_csv(config.sensors.gps.output.path, observations)) {
            return 1;
        }
    }
    if (estimator && config.estimator.output.write_csv) {
        if (!rsse::write_estimate_csv(config.estimator.output.path, estimates)) {
            return 1;
        }
    }

    std::ostringstream summary;
    summary << "Simulated " << n_steps << " steps (" << trajectory.size()
            << " samples). "
            << (config.output.write_csv ? ("Wrote " + config.output.path)
                                        : "No output file written");
    if (gps_schedule) {
        summary << "; GPS: " << observations.size() << " observations";
        if (config.sensors.gps.output.write_csv) {
            summary << ", wrote " << config.sensors.gps.output.path;
        } else {
            summary << ", no GPS output file written";
        }
    } else {
        summary << "; GPS disabled";
    }
    if (estimator) {
        summary << "; estimator: " << estimates.size() << " estimates";
        if (config.estimator.output.write_csv) {
            summary << ", wrote " << config.estimator.output.path;
        } else {
            summary << ", no estimate output file written";
        }
    } else {
        summary << "; estimator disabled";
    }
    std::cout << summary.str() << '\n';
    return 0;
}
