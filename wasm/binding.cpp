#include <emscripten/bind.h>
#include <emscripten/val.h>

#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "robot_simulator_state_estimation/experiment_runner.hpp"

namespace {

using robot_simulator_state_estimation::Control;
using robot_simulator_state_estimation::ExperimentConfig;
using robot_simulator_state_estimation::ExperimentRunner;
using robot_simulator_state_estimation::Observation;
using robot_simulator_state_estimation::State;
using robot_simulator_state_estimation::StepFrame;

// JS-friendly mirror of StepFrame. The vector/optional fields are emscripten::val:
// embind's own register_vector produces VectorDouble objects (not JS arrays,
// Array.isArray() === false) and its optional wire conversion maps nullopt to
// undefined, but the plan's contract (design decision 3 + the reset tests) is
// real JS arrays and null. val::array(std::vector) yields a real array and
// val::null() is null. covariance is the row-major flattened 3x3 (9 elements).
struct StepFrameView {
    double time = 0.0;
    emscripten::val trueState;
    emscripten::val estimate;      // null when the estimator is disabled
    emscripten::val covariance;    // null when the estimator is disabled
    emscripten::val gpsObs;        // null when no GPS observation at this time
    emscripten::val encoderTicks;  // null when no encoder observation
};

std::vector<double> to_vector(const State& v) { return {v[0], v[1], v[2]}; }
std::vector<double> to_vector(const Observation& v) { return {v[0], v[1]}; }

std::vector<double> flatten(const Eigen::Matrix3d& m) {
    std::vector<double> out;
    out.reserve(9);
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            out.push_back(m(i, j));
    return out;
}

StepFrameView to_view(const StepFrame& frame) {
    StepFrameView view;
    view.time = frame.time;
    view.trueState = emscripten::val::array(to_vector(frame.true_state));
    view.estimate = frame.estimate
                         ? emscripten::val::array(to_vector(*frame.estimate))
                         : emscripten::val::null();
    view.covariance = frame.covariance
                          ? emscripten::val::array(flatten(*frame.covariance))
                          : emscripten::val::null();
    view.gpsObs = frame.gps_observation
                      ? emscripten::val::array(to_vector(*frame.gps_observation))
                      : emscripten::val::null();
    view.encoderTicks = frame.encoder_ticks
                            ? emscripten::val::array(to_vector(*frame.encoder_ticks))
                            : emscripten::val::null();
    return view;
}

// Single-instance API (ADR 2026-12-25-wasm-binding): one static runner,
// re-initialized from the parsed config on every call. reset() rebuilds all
// components and accumulated state, so reuse across configs is safe.
// Shared by wasm_reset / wasm_step / wasm_result; null until the first
// wasm_reset (per-module-instance: a fresh createModule() starts over).
std::optional<ExperimentRunner>& runner_storage() {
    static std::optional<ExperimentRunner> runner;
    return runner;
}

StepFrameView wasm_reset(const std::string& json) {
    ExperimentConfig config;
    std::string error;
    if (!robot_simulator_state_estimation::parse_experiment_config_json(json, config, error)) {
        throw std::runtime_error(error);
    }
    if (!robot_simulator_state_estimation::validate_experiment_config(config, error)) {
        throw std::runtime_error(error);
    }
    auto& runner = runner_storage();
    if (!runner) runner.emplace(config);
    return to_view(runner->reset(config));
}

// Advances one dt under control (v, omega). Returns JS null at the end of a
// bounded run (C++ nullopt); unbounded runs supply frames forever. Throws
// std::logic_error before the first wasm_reset.
emscripten::val wasm_step(double v, double omega) {
    auto& runner = runner_storage();
    if (!runner) throw std::logic_error("step() requires reset() first");
    const Control control{v, omega};
    const std::optional<StepFrame> frame = runner->step(control);
    if (!frame) return emscripten::val::null();
    return emscripten::val(to_view(*frame));
}

// Accumulated data as {time, ...} sample objects (arrays mirror the CSV
// columns: state/estimate are [x, y, theta], observation is [x, y]) plus the
// warnings string array. Empty arrays when no experiment has been reset yet.
emscripten::val wasm_result() {
    std::vector<emscripten::val> trajectory;
    std::vector<emscripten::val> observations;
    std::vector<emscripten::val> encoder_observations;
    std::vector<emscripten::val> estimates;
    std::vector<emscripten::val> warnings;
    if (runner_storage()) {
        const auto data = runner_storage()->result();
        for (const auto& p : data.trajectory) {
            emscripten::val sample = emscripten::val::object();
            sample.set("time", p.time);
            sample.set("state", emscripten::val::array(to_vector(p.state)));
            trajectory.push_back(std::move(sample));
        }
        for (const auto& s : data.observations) {
            emscripten::val sample = emscripten::val::object();
            sample.set("time", s.time);
            sample.set("observation", emscripten::val::array(to_vector(s.observation)));
            observations.push_back(std::move(sample));
        }
        for (const auto& s : data.encoder_observations) {
            emscripten::val sample = emscripten::val::object();
            sample.set("time", s.time);
            sample.set("observation", emscripten::val::array(to_vector(s.observation)));
            encoder_observations.push_back(std::move(sample));
        }
        for (const auto& s : data.estimates) {
            emscripten::val sample = emscripten::val::object();
            sample.set("time", s.time);
            sample.set("estimate", emscripten::val::array(to_vector(s.estimate)));
            estimates.push_back(std::move(sample));
        }
        for (const auto& w : data.warnings) {
            warnings.push_back(emscripten::val::u8string(w.c_str()));
        }
    }
    emscripten::val result = emscripten::val::object();
    result.set("trajectory", emscripten::val::array(trajectory.begin(), trajectory.end()));
    result.set("observations", emscripten::val::array(observations.begin(), observations.end()));
    result.set("estimates", emscripten::val::array(estimates.begin(), estimates.end()));
    result.set("encoderObservations",
                emscripten::val::array(encoder_observations.begin(), encoder_observations.end()));
    result.set("warnings", emscripten::val::array(warnings.begin(), warnings.end()));
    return result;
}

}  // namespace

EMSCRIPTEN_BINDINGS(version) {
    emscripten::function("wasm_version", +[] { return std::string("0.0.1"); });
}

EMSCRIPTEN_BINDINGS(step_frame) {
    emscripten::value_object<StepFrameView>("StepFrameView")
        .field("time", &StepFrameView::time)
        .field("trueState", &StepFrameView::trueState)
        .field("estimate", &StepFrameView::estimate)
        .field("covariance", &StepFrameView::covariance)
        .field("gpsObs", &StepFrameView::gpsObs)
        .field("encoderTicks", &StepFrameView::encoderTicks);
    emscripten::function("wasm_reset", &wasm_reset);
    emscripten::function("wasm_step", &wasm_step);
    emscripten::function("wasm_result", &wasm_result);
}
