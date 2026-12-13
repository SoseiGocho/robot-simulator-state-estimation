#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_SIMULATOR_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_SIMULATOR_HPP

#include <memory>

#include "robot_simulator_state_estimation/angle.hpp"
#include "robot_simulator_state_estimation/integrator.hpp"
#include "robot_simulator_state_estimation/type.hpp"

namespace robot_simulator_state_estimation {

class Simulator {
public:
    // Ownership of `integrator` is transferred to the Simulator. Defaults to
    // ExactIntegrator (closed-form unicycle arc).
    explicit Simulator(const SimulationConfig& config, const State& initial_state = State::Zero(),
                       std::unique_ptr<Integrator> integrator = std::make_unique<ExactIntegrator>())
        : config_(config), state_(initial_state), integrator_(std::move(integrator)) {}

    void step(const Control& control) {
        state_ = integrator_->step(state_, control, config_.dt);
        state_[2] = detail::normalize_angle(state_[2]);  // integrators do not wrap theta
    }

    State state() const { return state_; }

    // Sets the internal state from outside (used to write a perturbed state
    // back after process noise, e.g. by NoisySimulator). Does not wrap theta;
    // callers that need the [-pi, pi] invariant must normalize first.
    void set_state(const State& state) { state_ = state; }

private:
    SimulationConfig config_;
    State state_ = State::Zero();
    std::unique_ptr<Integrator> integrator_;
};

}

#endif
