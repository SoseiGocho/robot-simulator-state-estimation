#include "robot_simulator_state_estimation/config.hpp"

#include <nlohmann/json.hpp>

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
        "v", "w", "dt", "duration", "seed", "initial_state"};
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
    if (!read_optional_number(sim, "duration", config.simulation.duration, error)) {
        return false;
    }
    if (!read_optional_uint(sim, "seed", config.simulation.seed,
                            std::numeric_limits<std::uint32_t>::max(), error)) {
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

bool parse_output(const json& out, ExperimentConfig& config, std::string& error) {
    if (!require_object(out, "'output'", error)) {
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
            config.output.write_csv = true;
        } else if (format == "none") {
            config.output.write_csv = false;
        } else {
            error = "field 'format' must be 'csv' or 'none'";
            return false;
        }
    }

    if (!read_optional_string(out, "path", config.output.path, error)) {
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

    static const std::vector<std::string> allowed_top = {"simulator", "output"};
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
        config.simulation.dt, config.simulation.duration,
        config.initial_state[0], config.initial_state[1], config.initial_state[2]};
    const char* names[] = {
        "simulator.v", "simulator.w", "simulator.dt", "simulator.duration",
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
    if (!(config.simulation.duration > 0.0)) {
        error = "simulator.duration must be positive";
        return false;
    }
    return true;
}

}
