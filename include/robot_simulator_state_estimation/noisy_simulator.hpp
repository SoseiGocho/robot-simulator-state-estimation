#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_NOISY_SIMULATOR_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_NOISY_SIMULATOR_HPP

#include <memory>

#include "robot_simulator_state_estimation/angle.hpp"
#include "robot_simulator_state_estimation/integrator.hpp"
#include "robot_simulator_state_estimation/process_noise.hpp"
#include "robot_simulator_state_estimation/rng_streams.hpp"
#include "robot_simulator_state_estimation/simulator.hpp"
#include "robot_simulator_state_estimation/type.hpp"

namespace robot_simulator_state_estimation {

// A simulator whose true trajectory is perturbed by process noise with
// feedback: every step advances the underlying deterministic Simulator, adds
// one process-noise sample to the resulting state, and writes the perturbed
// state back, so perturbations accumulate (a random walk around the nominal
// trajectory). Observations taken from state() see the perturbed state.
class NoisySimulator {
public:
    // `process_noise` may be null (disabled), in which case no perturbation
    // is applied and the trajectory matches Simulator exactly. `streams` is
    // not owned; it must outlive this object. Ownership of `integrator` is
    // transferred to the underlying Simulator; the default ExactIntegrator
    // preserves the behavior of existing 4-argument calls.
    explicit NoisySimulator(const SimulationConfig& config, const State& initial_state,
                            std::unique_ptr<ProcessNoiseModel> process_noise,
                            RngStreams& streams,
                            std::unique_ptr<Integrator> integrator = std::make_unique<ExactIntegrator>())
        : simulator_(config, initial_state, std::move(integrator)),
          dt_(config.dt),
          process_noise_(std::move(process_noise)),
          streams_(&streams) {}

    void step(const Control& control) {
        simulator_.step(control);  // deterministic transition
        if (process_noise_) {
            State perturbed = process_noise_->apply(simulator_.state(), dt_, *streams_);
            perturbed[2] = detail::normalize_angle(perturbed[2]);
            simulator_.set_state(perturbed);  // feedback write-back
        }
    }

    State state() const { return simulator_.state(); }

private:
    Simulator simulator_;
    double dt_;
    std::unique_ptr<ProcessNoiseModel> process_noise_;
    RngStreams* streams_;  // not owned; the caller guarantees it outlives this object
};

}  // namespace robot_simulator_state_estimation

#endif
