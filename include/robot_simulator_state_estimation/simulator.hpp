#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_SIMULATOR_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_SIMULATOR_HPP

#include "robot_simulator_state_estimation/motion_model.hpp"
#include "robot_simulator_state_estimation/type.hpp"

namespace robot_simulator_state_estimation {

class Simulator {
public:
    explicit Simulator(const SimulationConfig& config, const State& initial_state = State::Zero())
        : config_(config), state_(initial_state) {}

    void step(const Control& control) {
        state_ = motion_model_.predict(state_, control, config_.dt);
    }

    State state() const { return state_; }

    // Sets the internal state from outside (used to write a perturbed state
    // back after process noise, e.g. by NoisySimulator). Does not wrap theta;
    // callers that need the [-pi, pi] invariant must normalize first.
    void set_state(const State& state) { state_ = state; }

private:
    SimulationConfig config_;
    MotionModel motion_model_;
    State state_ = State::Zero();
};

}

#endif
