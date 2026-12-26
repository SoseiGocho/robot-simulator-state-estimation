#include <emscripten/bind.h>

#include "robot_simulator_state_estimation/experiment_runner.hpp"

EMSCRIPTEN_BINDINGS(version) {
    emscripten::function("wasm_version", +[] { return std::string("0.0.1"); });
}
