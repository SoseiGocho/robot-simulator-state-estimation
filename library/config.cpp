#include "robot_simulator_state_estimation/config.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iterator>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

namespace robot_simulator_state_estimation {

namespace {

using json = nlohmann::json;

// Return true if `obj` is a JSON object; otherwise set `error` and return false.
bool require_object(const json& value, const std::string& context, std::string& error) {
    if (!value.is_object()) {
        error = context + " must be a JSON object";
        return false;
    }
    return true;
}

// Read an optional numeric field. If the key is present it must be a number;
// otherwise `out` is left unchanged. Returns false (with `error` set) on a
// type mismatch.
bool read_optional_number(const json& obj, const std::string& key, double& out, std::string& error) {
    auto it = obj.find(key);
    if (it == obj.end()) {
        return true;
    }
    if (!it->is_number()) {
        error = "field '" + key + "' must be a number";
        return false;
    }
    out = it->get<double>();
    return true;
}

// Read an optional integer field constrained to [0, max_value]. If the key is
// present it must be an integer within range; otherwise `out` is unchanged.
// Returns false (with `error` set) on a type mismatch or out-of-range value.
bool read_optional_uint(const json& obj, const std::string& key, std::uint32_t& out,
                        std::uint64_t max_value, std::string& error) {
    auto it = obj.find(key);
    if (it == obj.end()) {
        return true;
    }
    if (!it->is_number_integer()) {
        error = "field '" + key + "' must be an integer";
        return false;
    }
    const std::int64_t as_int = it->get<std::int64_t>();
    if (as_int < 0 || static_cast<std::uint64_t>(as_int) > max_value) {
        error = "field '" + key + "' must be in [0, " + std::to_string(max_value) + "]";
        return false;
    }
    out = static_cast<std::uint32_t>(as_int);
    return true;
}

// Read an optional string field; `out` is unchanged if the key is absent.
bool read_optional_string(const json& obj, const std::string& key, std::string& out, std::string& error) {
    auto it = obj.find(key);
    if (it == obj.end()) {
        return true;
    }
    if (!it->is_string()) {
        error = "field '" + key + "' must be a string";
        return false;
    }
    out = it->get<std::string>();
    return true;
}

// Read an optional boolean field; `out` is unchanged if the key is absent.
bool read_optional_bool(const json& obj, const std::string& key, bool& out, std::string& error) {
    auto it = obj.find(key);
    if (it == obj.end()) {
        return true;
    }
    if (!it->is_boolean()) {
        error = "field '" + key + "' must be a boolean";
        return false;
    }
    out = it->get<bool>();
    return true;
}

// Reject any key in `obj` that is not listed in `allowed`. Returns false (with
// `error` set) on the first unknown key.
bool reject_unknown_keys(const json& obj, const std::vector<std::string>& allowed, std::string& error) {
    for (auto it = obj.begin(); it != obj.end(); ++it) {
        const std::string key = it.key();
        bool known = false;
        for (const std::string& name : allowed) {
            if (key == name) {
                known = true;
                break;
            }
        }
        if (!known) {
            error = "unknown field '" + key + "'";
            return false;
        }
    }
    return true;
}

bool parse_simulator(const json& sim, ExperimentConfig& config, std::string& error) {
    if (!require_object(sim, "'simulator'", error)) {
        return false;
    }
    static const std::vector<std::string> allowed = {
        "v", "w", "dt", "duration", "seed", "integrator", "initial_state"};
    if (!reject_unknown_keys(sim, allowed, error)) {
        return false;
    }
    if (!read_optional_number(sim, "v", config.control[0], error)) {
        return false;
    }
    if (!read_optional_number(sim, "w", config.control[1], error)) {
        return false;
    }
    if (!read_optional_number(sim, "dt", config.simulation.dt, error)) {
        return false;
    }
    if (sim.contains("duration") && sim["duration"].is_null()) {
        config.simulation.duration = std::nullopt;
    } else {
        double duration_value = 0.0;
        if (!read_optional_number(sim, "duration", duration_value, error)) {
            return false;
        }
        if (sim.contains("duration")) {
            config.simulation.duration = duration_value;
        }
    }
    if (!read_optional_uint(sim, "seed", config.simulation.seed,
                            std::numeric_limits<std::uint32_t>::max(), error)) {
        return false;
    }
    if (!read_optional_string(sim, "integrator", config.simulation.integrator, error)) {
        return false;
    }

    auto init_it = sim.find("initial_state");
    if (init_it != sim.end()) {
        const json& init = *init_it;
        if (!require_object(init, "'initial_state'", error)) {
            return false;
        }
        static const std::vector<std::string> allowed_init = {"x", "y", "theta"};
        if (!reject_unknown_keys(init, allowed_init, error)) {
            return false;
        }
        if (!read_optional_number(init, "x", config.initial_state[0], error)) {
            return false;
        }
        if (!read_optional_number(init, "y", config.initial_state[1], error)) {
            return false;
        }
        if (!read_optional_number(init, "theta", config.initial_state[2], error)) {
            return false;
        }
    }
    return true;
}

// Parse an output section ("format" / "path") into `output`. `context` names
// the section in error messages (e.g. "'output'" or "'sensors.gps.output'").
bool parse_output_object(const json& out, const std::string& context,
                         OutputConfig& output, std::string& error) {
    if (!require_object(out, context, error)) {
        return false;
    }
    static const std::vector<std::string> allowed = {"format", "path"};
    if (!reject_unknown_keys(out, allowed, error)) {
        return false;
    }

    auto format_it = out.find("format");
    if (format_it != out.end()) {
        if (!format_it->is_string()) {
            error = "field 'format' must be a string";
            return false;
        }
        const std::string format = format_it->get<std::string>();
        if (format == "csv") {
            output.write_csv = true;
        } else if (format == "none") {
            output.write_csv = false;
        } else {
            error = "field 'format' must be 'csv' or 'none'";
            return false;
        }
    }

    if (!read_optional_string(out, "path", output.path, error)) {
        return false;
    }
    return true;
}

bool parse_output(const json& out, ExperimentConfig& config, std::string& error) {
    return parse_output_object(out, "'output'", config.output, error);
}

// Parse the noise section of a sensor: "enabled", "types", "sigma", "range",
// "spike_probability", "spike_sigma".
// The consistency between `types` and the parameters is delegated to
// check_noise_param_consistency; the values themselves are validated by
// validate_experiment_config.
bool parse_noise(const json& noise, NoiseConfig& config, std::string& error) {
    if (!require_object(noise, "'noise'", error)) {
        return false;
    }
    static const std::vector<std::string> allowed = {"enabled", "types", "sigma", "range",
                                                     "spike_probability", "spike_sigma"};
    if (!reject_unknown_keys(noise, allowed, error)) {
        return false;
    }

    if (!read_optional_bool(noise, "enabled", config.enabled, error)) {
        return false;
    }

    // Track which keys were given explicitly so that a parameter can be
    // rejected when its noise type is not listed.
    bool sigma_given = false;
    bool range_given = false;
    bool spike_probability_given = false;
    bool spike_sigma_given = false;

    auto types_it = noise.find("types");
    if (types_it != noise.end()) {
        if (!types_it->is_array()) {
            error = "field 'types' must be an array of strings";
            return false;
        }
        std::vector<std::string> types;
        for (const json& entry : *types_it) {
            if (!entry.is_string()) {
                error = "field 'types' must be an array of strings";
                return false;
            }
            types.push_back(entry.get<std::string>());
        }
        if (types.empty()) {
            error = "field 'types' must not be empty";
            return false;
        }
        for (const std::string& type : types) {
            if (type != "gaussian" && type != "uniform" && type != "spike") {
                error = "field 'types' contains unknown noise type '" + type + "'";
                return false;
            }
            if (std::count(types.begin(), types.end(), type) > 1) {
                error = "field 'types' contains duplicate noise type '" + type + "'";
                return false;
            }
        }
        config.types = std::move(types);
    }
    if (!read_optional_number(noise, "sigma", config.sigma, error)) {
        return false;
    }
    sigma_given = noise.contains("sigma");
    if (!read_optional_number(noise, "range", config.range, error)) {
        return false;
    }
    range_given = noise.contains("range");
    if (!read_optional_number(noise, "spike_probability", config.spike_probability, error)) {
        return false;
    }
    spike_probability_given = noise.contains("spike_probability");
    if (!read_optional_number(noise, "spike_sigma", config.spike_sigma, error)) {
        return false;
    }
    spike_sigma_given = noise.contains("spike_sigma");

    const NoiseParamGivens given{sigma_given, range_given, spike_probability_given,
                                 spike_sigma_given};
    if (!check_noise_param_consistency(config, given, error)) {
        return false;
    }
    return true;
}

// Parse the GPS sensor section: "enabled", "period", "noise", "output".
bool parse_gps(const json& gps, GpsSensorConfig& config, std::string& error) {
    if (!require_object(gps, "'sensors.gps'", error)) {
        return false;
    }
    static const std::vector<std::string> allowed = {"enabled", "period", "noise", "output"};
    if (!reject_unknown_keys(gps, allowed, error)) {
        return false;
    }

    if (!read_optional_bool(gps, "enabled", config.enabled, error)) {
        return false;
    }
    if (!read_optional_number(gps, "period", config.period, error)) {
        return false;
    }

    auto noise_it = gps.find("noise");
    if (noise_it != gps.end() && !parse_noise(*noise_it, config.noise, error)) {
        return false;
    }
    auto output_it = gps.find("output");
    if (output_it != gps.end()
        && !parse_output_object(*output_it, "'sensors.gps.output'", config.output, error)) {
        return false;
    }
    return true;
}

// Parse the robot section: "wheel_radius", "track_width",
// "counts_per_revolution". The values themselves are validated by
// validate_experiment_config.
bool parse_robot(const json& robot, RobotConfig& config, std::string& error) {
    if (!require_object(robot, "'robot'", error)) {
        return false;
    }
    static const std::vector<std::string> allowed = {"wheel_radius", "track_width",
                                                     "counts_per_revolution"};
    if (!reject_unknown_keys(robot, allowed, error)) {
        return false;
    }
    if (!read_optional_number(robot, "wheel_radius", config.wheel_radius, error)) {
        return false;
    }
    if (!read_optional_number(robot, "track_width", config.track_width, error)) {
        return false;
    }
    if (!read_optional_number(robot, "counts_per_revolution", config.counts_per_revolution,
                              error)) {
        return false;
    }
    return true;
}

// Parse the encoder sensor section: "enabled", "period", "output".
bool parse_encoders(const json& encoders, EncoderSensorConfig& config, std::string& error) {
    if (!require_object(encoders, "'sensors.encoders'", error)) {
        return false;
    }
    static const std::vector<std::string> allowed = {"enabled", "period", "output"};
    if (!reject_unknown_keys(encoders, allowed, error)) {
        return false;
    }

    if (!read_optional_bool(encoders, "enabled", config.enabled, error)) {
        return false;
    }
    if (!read_optional_number(encoders, "period", config.period, error)) {
        return false;
    }

    auto output_it = encoders.find("output");
    if (output_it != encoders.end()
        && !parse_output_object(*output_it, "'sensors.encoders.output'", config.output, error)) {
        return false;
    }
    return true;
}

// Parse the process_noise section: "enabled", "sigma_x", "sigma_y",
// "sigma_theta". The sigmas are continuous-time noise spectral densities;
// the values themselves are validated by validate_experiment_config.
bool parse_process_noise(const json& pn, ProcessNoiseConfig& config, std::string& error) {
    if (!require_object(pn, "'process_noise'", error)) {
        return false;
    }
    static const std::vector<std::string> allowed = {"enabled", "sigma_x", "sigma_y",
                                                     "sigma_theta"};
    if (!reject_unknown_keys(pn, allowed, error)) {
        return false;
    }
    if (!read_optional_bool(pn, "enabled", config.enabled, error)) {
        return false;
    }
    if (!read_optional_number(pn, "sigma_x", config.sigma_x, error)) {
        return false;
    }
    if (!read_optional_number(pn, "sigma_y", config.sigma_y, error)) {
        return false;
    }
    if (!read_optional_number(pn, "sigma_theta", config.sigma_theta, error)) {
        return false;
    }
    return true;
}

bool parse_sensors(const json& sensors, ExperimentConfig& config, std::string& error) {
    if (!require_object(sensors, "'sensors'", error)) {
        return false;
    }
    static const std::vector<std::string> allowed = {"gps", "encoders"};
    if (!reject_unknown_keys(sensors, allowed, error)) {
        return false;
    }

    auto gps_it = sensors.find("gps");
    if (gps_it != sensors.end() && !parse_gps(*gps_it, config.sensors.gps, error)) {
        return false;
    }
    auto encoders_it = sensors.find("encoders");
    if (encoders_it != sensors.end()
        && !parse_encoders(*encoders_it, config.sensors.encoders, error)) {
        return false;
    }
    return true;
}

// Parse the estimator section: "enabled", "type", "integrator", "q_x",
// "q_y", "q_theta", "r_x", "r_y", "p0_x", "p0_y", "p0_theta", "output".
// The q_* values are continuous-time noise spectral densities; the values
// themselves are validated by validate_experiment_config. r_x / r_y are
// optional and stored as std::optional, so "unset" stays distinguishable
// from "set to 0"; when unset, R is derived from the GPS noise model at
// runtime. The nested output section reuses parse_output_object.
bool parse_estimator(const json& est, EstimatorConfig& config, std::string& error) {
    if (!require_object(est, "'estimator'", error)) {
        return false;
    }
    static const std::vector<std::string> allowed = {"enabled", "type", "integrator",
                                                     "q_x", "q_y", "q_theta",
                                                     "r_x", "r_y",
                                                     "p0_x", "p0_y", "p0_theta", "output"};
    if (!reject_unknown_keys(est, allowed, error)) {
        return false;
    }
    if (!read_optional_bool(est, "enabled", config.enabled, error)) {
        return false;
    }
    if (!read_optional_string(est, "type", config.type, error)) {
        return false;
    }
    if (!read_optional_string(est, "integrator", config.integrator, error)) {
        return false;
    }
    if (!read_optional_number(est, "q_x", config.q_x, error)) {
        return false;
    }
    if (!read_optional_number(est, "q_y", config.q_y, error)) {
        return false;
    }
    if (!read_optional_number(est, "q_theta", config.q_theta, error)) {
        return false;
    }
    double r_x_value = 0.0;
    if (!read_optional_number(est, "r_x", r_x_value, error)) {
        return false;
    }
    if (est.contains("r_x")) {
        config.r_x = r_x_value;
    }
    double r_y_value = 0.0;
    if (!read_optional_number(est, "r_y", r_y_value, error)) {
        return false;
    }
    if (est.contains("r_y")) {
        config.r_y = r_y_value;
    }
    if (!read_optional_number(est, "p0_x", config.p0_x, error)) {
        return false;
    }
    if (!read_optional_number(est, "p0_y", config.p0_y, error)) {
        return false;
    }
    if (!read_optional_number(est, "p0_theta", config.p0_theta, error)) {
        return false;
    }
    auto output_it = est.find("output");
    if (output_it != est.end()
        && !parse_output_object(*output_it, "'estimator.output'", config.output, error)) {
        return false;
    }
    return true;
}

}  // namespace

bool parse_experiment_config_json(const std::string& json_text,
                                  ExperimentConfig& config,
                                  std::string& error) {
    json document;
    try {
        document = json::parse(json_text);
    } catch (const json::exception& e) {
        error = std::string("invalid JSON: ") + e.what();
        return false;
    }

    if (!require_object(document, "configuration", error)) {
        return false;
    }

    static const std::vector<std::string> allowed_top = {"simulator", "output", "metrics",
                                                         "process_noise", "robot", "sensors",
                                                         "estimator"};
    if (!reject_unknown_keys(document, allowed_top, error)) {
        return false;
    }

    // Parse into a fresh config so that `config` is left untouched on failure.
    ExperimentConfig parsed;
    auto sim_it = document.find("simulator");
    if (sim_it != document.end() && !parse_simulator(*sim_it, parsed, error)) {
        return false;
    }
    auto out_it = document.find("output");
    if (out_it != document.end() && !parse_output(*out_it, parsed, error)) {
        return false;
    }
    auto metrics_it = document.find("metrics");
    if (metrics_it != document.end()
        && !parse_output_object(*metrics_it, "'metrics'", parsed.metrics, error)) {
        return false;
    }
    auto pn_it = document.find("process_noise");
    if (pn_it != document.end() && !parse_process_noise(*pn_it, parsed.process_noise, error)) {
        return false;
    }
    auto robot_it = document.find("robot");
    if (robot_it != document.end() && !parse_robot(*robot_it, parsed.robot, error)) {
        return false;
    }
    auto sensors_it = document.find("sensors");
    if (sensors_it != document.end() && !parse_sensors(*sensors_it, parsed, error)) {
        return false;
    }
    auto est_it = document.find("estimator");
    if (est_it != document.end() && !parse_estimator(*est_it, parsed.estimator, error)) {
        return false;
    }

    config = parsed;
    return true;
}

bool load_experiment_config(const std::string& path,
                            ExperimentConfig& config,
                            std::string& error) {
    std::ifstream ifs(path);
    if (!ifs) {
        error = "cannot open configuration file: " + path;
        return false;
    }

    std::ostringstream buffer;
    buffer << ifs.rdbuf();
    if (ifs.bad()) {
        error = "cannot read configuration file: " + path;
        return false;
    }

    return parse_experiment_config_json(buffer.str(), config, error);
}

bool validate_experiment_config(const ExperimentConfig& config, std::string& error) {
    const double values[] = {
        config.control[0], config.control[1],
        config.simulation.dt,
        config.initial_state[0], config.initial_state[1], config.initial_state[2]};
    const char* names[] = {
        "simulator.v", "simulator.w", "simulator.dt",
        "simulator.initial_state.x", "simulator.initial_state.y",
        "simulator.initial_state.theta"};
    for (std::size_t i = 0; i < std::size(values); ++i) {
        if (!std::isfinite(values[i])) {
            error = std::string(names[i]) + " must be a finite number";
            return false;
        }
    }

    if (!(config.simulation.dt > 0.0)) {
        error = "simulator.dt must be positive";
        return false;
    }
    // duration is optional: nullopt means unbounded and is valid.
    if (config.simulation.duration.has_value()) {
        if (!std::isfinite(*config.simulation.duration)) {
            error = "simulator.duration must be a finite number";
            return false;
        }
        if (!(*config.simulation.duration > 0.0)) {
            error = "simulator.duration must be positive";
            return false;
        }
    }
    if (config.simulation.integrator != "euler" && config.simulation.integrator != "rk4" &&
        config.simulation.integrator != "exact") {
        error = "simulator.integrator must be 'euler', 'rk4' or 'exact'";
        return false;
    }

    // Process noise settings.
    const ProcessNoiseConfig& pn = config.process_noise;
    if (!std::isfinite(pn.sigma_x) || !(pn.sigma_x >= 0.0)) {
        error = "process_noise.sigma_x must be a non-negative finite number";
        return false;
    }
    if (!std::isfinite(pn.sigma_y) || !(pn.sigma_y >= 0.0)) {
        error = "process_noise.sigma_y must be a non-negative finite number";
        return false;
    }
    if (!std::isfinite(pn.sigma_theta) || !(pn.sigma_theta >= 0.0)) {
        error = "process_noise.sigma_theta must be a non-negative finite number";
        return false;
    }

    // Estimator settings.
    const EstimatorConfig& est = config.estimator;
    if (est.type != "ekf" && est.type != "kf") {
        error = "estimator.type must be 'ekf' or 'kf'";
        return false;
    }
    if (est.integrator != "euler" && est.integrator != "rk4" && est.integrator != "exact") {
        error = "estimator.integrator must be 'euler', 'rk4' or 'exact'";
        return false;
    }
    if (est.type == "kf" && est.integrator == "exact") {
        error = "estimator.integrator 'exact' is incompatible with estimator.type 'kf': "
                "the exact unicycle solution has no theta = 0 linearization";
        return false;
    }
    if (!std::isfinite(est.q_x) || !(est.q_x >= 0.0)) {
        error = "estimator.q_x must be a non-negative finite number";
        return false;
    }
    if (!std::isfinite(est.q_y) || !(est.q_y >= 0.0)) {
        error = "estimator.q_y must be a non-negative finite number";
        return false;
    }
    if (!std::isfinite(est.q_theta) || !(est.q_theta >= 0.0)) {
        error = "estimator.q_theta must be a non-negative finite number";
        return false;
    }
    if (!std::isfinite(est.p0_x) || !(est.p0_x >= 0.0)) {
        error = "estimator.p0_x must be a non-negative finite number";
        return false;
    }
    if (!std::isfinite(est.p0_y) || !(est.p0_y >= 0.0)) {
        error = "estimator.p0_y must be a non-negative finite number";
        return false;
    }
    if (!std::isfinite(est.p0_theta) || !(est.p0_theta >= 0.0)) {
        error = "estimator.p0_theta must be a non-negative finite number";
        return false;
    }
    // r_* is optional; only check it when it was given.
    if (est.r_x.has_value() && (!std::isfinite(*est.r_x) || !(*est.r_x >= 0.0))) {
        error = "estimator.r_x must be a non-negative finite number";
        return false;
    }
    if (est.r_y.has_value() && (!std::isfinite(*est.r_y) || !(*est.r_y >= 0.0))) {
        error = "estimator.r_y must be a non-negative finite number";
        return false;
    }

    // Robot parameters (used by the EncoderSensor; must be positive).
    const RobotConfig& robot = config.robot;
    if (!std::isfinite(robot.wheel_radius) || !(robot.wheel_radius > 0.0)) {
        error = "robot.wheel_radius must be a positive finite number";
        return false;
    }
    if (!std::isfinite(robot.track_width) || !(robot.track_width > 0.0)) {
        error = "robot.track_width must be a positive finite number";
        return false;
    }
    if (!std::isfinite(robot.counts_per_revolution) || !(robot.counts_per_revolution > 0.0)) {
        error = "robot.counts_per_revolution must be a positive finite number";
        return false;
    }

    // Sensor settings.
    const GpsSensorConfig& gps = config.sensors.gps;
    if (!std::isfinite(gps.period) || !(gps.period > 0.0)) {
        error = "sensors.gps.period must be a positive finite number";
        return false;
    }
    if (!std::isfinite(gps.noise.sigma) || !(gps.noise.sigma >= 0.0)) {
        error = "sensors.gps.noise.sigma must be a non-negative finite number";
        return false;
    }
    if (!std::isfinite(gps.noise.range) || !(gps.noise.range >= 0.0)) {
        error = "sensors.gps.noise.range must be a non-negative finite number";
        return false;
    }
    if (!std::isfinite(gps.noise.spike_probability) ||
        !(gps.noise.spike_probability >= 0.0 && gps.noise.spike_probability <= 1.0)) {
        error = "sensors.gps.noise.spike_probability must be in [0, 1]";
        return false;
    }
    if (!std::isfinite(gps.noise.spike_sigma) || !(gps.noise.spike_sigma >= 0.0)) {
        error = "sensors.gps.noise.spike_sigma must be a non-negative finite number";
        return false;
    }
    if (gps.noise.types.empty()) {
        error = "sensors.gps.noise.types must not be empty";
        return false;
    }
    for (const std::string& type : gps.noise.types) {
        if (type != "gaussian" && type != "uniform" && type != "spike") {
            error = "sensors.gps.noise.types contains unknown type '" + type + "'";
            return false;
        }
        if (std::count(gps.noise.types.begin(), gps.noise.types.end(), type) > 1) {
            error = "sensors.gps.noise.types contains duplicate type '" + type + "'";
            return false;
        }
    }

    const EncoderSensorConfig& encoders = config.sensors.encoders;
    if (!std::isfinite(encoders.period) || !(encoders.period > 0.0)) {
        error = "sensors.encoders.period must be a positive finite number";
        return false;
    }
    return true;
}

bool check_noise_param_consistency(const NoiseConfig& config,
                                   const NoiseParamGivens& given,
                                   std::string& error) {
    // A parameter is only meaningful for a listed noise type.
    const bool has_gaussian =
        std::find(config.types.begin(), config.types.end(), "gaussian") != config.types.end();
    const bool has_uniform =
        std::find(config.types.begin(), config.types.end(), "uniform") != config.types.end();
    const bool has_spike =
        std::find(config.types.begin(), config.types.end(), "spike") != config.types.end();
    if (given.sigma && !has_gaussian) {
        error = "field 'sigma' requires 'gaussian' in 'types'";
        return false;
    }
    if (given.range && !has_uniform) {
        error = "field 'range' requires 'uniform' in 'types'";
        return false;
    }
    if (given.spike_probability && !has_spike) {
        error = "field 'spike_probability' requires 'spike' in 'types'";
        return false;
    }
    if (given.spike_sigma && !has_spike) {
        error = "field 'spike_sigma' requires 'spike' in 'types'";
        return false;
    }
    return true;
}

}
