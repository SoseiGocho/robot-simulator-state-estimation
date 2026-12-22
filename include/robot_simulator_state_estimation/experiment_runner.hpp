#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_EXPERIMENT_RUNNER_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_EXPERIMENT_RUNNER_HPP

#include <cmath>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "robot_simulator_state_estimation/config.hpp"
#include "robot_simulator_state_estimation/csv_writer.hpp"
#include "robot_simulator_state_estimation/encoder_sensor.hpp"
#include "robot_simulator_state_estimation/gps_sensor.hpp"
#include "robot_simulator_state_estimation/integrator.hpp"
#include "robot_simulator_state_estimation/kinematics.hpp"
#include "robot_simulator_state_estimation/noise_model.hpp"
#include "robot_simulator_state_estimation/noisy_simulator.hpp"
#include "robot_simulator_state_estimation/observation_schedule.hpp"
#include "robot_simulator_state_estimation/process_noise.hpp"
#include "robot_simulator_state_estimation/rng_streams.hpp"
#include "robot_simulator_state_estimation/state_estimator.hpp"
#include "robot_simulator_state_estimation/state_estimator_factory.hpp"
#include "robot_simulator_state_estimation/type.hpp"

namespace robot_simulator_state_estimation {

// Everything a single experiment run produces: the true trajectory, the
// recorded sensor observations, the state-estimate history, and the warnings
// collected while setting up the run (e.g. a partially specified estimator R).
struct ExperimentResult {
    std::vector<TrajectoryPoint> trajectory;
    std::vector<ObservationSample> observations;
    std::vector<EncoderSample> encoder_observations;  // log-only; never fed to the estimator
    std::vector<EstimateSample> estimates;
    std::vector<std::string> warnings;
};

// Runs one experiment: simulates the true trajectory, records GPS
// observations whenever the schedule says due, records encoder tick
// observations (log-only, never fed to the estimator) on the encoder
// schedule, and (when enabled) runs the state estimator alongside. The
// loop mirrors the CLI's main(): the estimator predicts under the control
// input, the simulator steps, and an observation is computed at every
// scheduled time from the (perturbed) true state and fed to both the
// observation log and the estimator update.
//
// `run()` is intended for a single execution per runner. A `step()` /
// `reset()` interface for interactive (WebUI) use will be added later as a
// backward-compatible extension.
//
// Not copyable or movable: the members include unique_ptrs, and the
// NoisySimulator holds a non-owning pointer to rng_streams_, which must
// outlive it.
class ExperimentRunner {
public:
    // Builds every component from `config`: the process-noise model (when
    // enabled), the GPS schedule and noise model (when GPS is enabled), the
    // encoder sensor and schedule (from config.robot; schedule only when
    // encoders are enabled), and the state estimator (when enabled). The
    // estimator's observation covariance R is derived via
    // derive_observation_covariance; a warning about a partially specified
    // r_x / r_y is stored in the result's warnings. Throws whatever the
    // underlying factories throw for invalid settings.
    explicit ExperimentRunner(const ExperimentConfig& config)
        : config_(config),
          rng_streams_(config.simulation.seed),
          gps_noise_(config.sensors.gps.enabled && config.sensors.gps.noise.enabled
                         ? create_noise_model(config.sensors.gps.noise)
                         : nullptr),
          gps_schedule_(config.sensors.gps.enabled
                            ? std::make_unique<ObservationSchedule>(config.sensors.gps.period)
                            : nullptr),
          encoder_(config.robot),
          encoder_schedule_(config.sensors.encoders.enabled
                                ? std::make_unique<ObservationSchedule>(
                                      config.sensors.encoders.period)
                                : nullptr),
          simulator_(config.simulation, config.initial_state,
                     config.process_noise.enabled
                         ? create_process_noise_model(config.process_noise)
                         : nullptr,
                     rng_streams_,
                     create_integrator(config.simulation.integrator,
                                       std::make_unique<UnicycleKinematics>())),
          estimator_(nullptr) {
        if (config_.estimator.enabled) {
            std::string warning;
            const Eigen::Matrix2d R =
                derive_observation_covariance(config_.estimator, gps_noise_.get(), warning);
            if (!warning.empty()) {
                warnings_.push_back(warning);
            }
            estimator_ = create_state_estimator(config_.estimator, config_.initial_state, R);
        }
    }

    ExperimentRunner(const ExperimentRunner&) = delete;
    ExperimentRunner& operator=(const ExperimentRunner&) = delete;
    ExperimentRunner(ExperimentRunner&&) = delete;
    ExperimentRunner& operator=(ExperimentRunner&&) = delete;

    // Runs the experiment once and returns all recorded data. All randomness
    // is owned by this runner and seeded from config.simulation.seed, so two
    // runners built from the same config produce identical results.
    ExperimentResult run() {
        ExperimentResult result;
        const long n_steps =
            static_cast<long>(std::lround(config_.simulation.duration / config_.simulation.dt));
        result.trajectory.reserve(static_cast<std::size_t>(n_steps) + 1);
        if (estimator_) {
            result.estimates.reserve(static_cast<std::size_t>(n_steps) + 1);
        }

        // Compute an observation at the current (perturbed) simulator state
        // (with noise if configured). Called at t = 0 and whenever the
        // schedule says due; the result feeds both the observation log and
        // the estimator update.
        auto compute_observation = [&]() -> Observation {
            Observation obs = gps_sensor_.observe(simulator_.state());
            if (gps_noise_) {
                obs = gps_noise_->apply(obs, rng_streams_);
            }
            return obs;
        };

        result.trajectory.push_back({0.0, simulator_.state()});
        if (gps_schedule_ && gps_schedule_->due(0.0)) {
            const Observation obs = compute_observation();
            result.observations.push_back({0.0, obs});
            if (estimator_) {
                estimator_->update(obs);
            }
        }
        // Encoder observations are log-only: recorded on the encoder
        // schedule but never passed to the estimator update.
        if (encoder_schedule_ && encoder_schedule_->due(0.0)) {
            result.encoder_observations.push_back({0.0, encoder_.observe(simulator_.state())});
        }
        if (estimator_) {
            result.estimates.push_back({0.0, estimator_->state()});
        }
        for (long k = 1; k <= n_steps; ++k) {
            if (estimator_) {
                estimator_->predict(config_.control, config_.simulation.dt);
            }
            simulator_.step(config_.control);
            const double time = k * config_.simulation.dt;
            result.trajectory.push_back({time, simulator_.state()});
            if (gps_schedule_ && gps_schedule_->due(time)) {
                const Observation obs = compute_observation();
                result.observations.push_back({time, obs});
                if (estimator_) {
                    estimator_->update(obs);
                }
            }
            if (encoder_schedule_ && encoder_schedule_->due(time)) {
                result.encoder_observations.push_back(
                    {time, encoder_.observe(simulator_.state())});
            }
            if (estimator_) {
                result.estimates.push_back({time, estimator_->state()});
            }
        }
        result.warnings = warnings_;
        return result;
    }

private:
    ExperimentConfig config_;
    // Declared before simulator_ on purpose: NoisySimulator holds a
    // non-owning pointer to rng_streams_ and must not outlive it. Seeded
    // from the experiment seed; realized noise values change relative to
    // pre-RngStreams runs (ADR 2026-12-19, Decision 5).
    RngStreams rng_streams_;
    std::unique_ptr<NoiseModel> gps_noise_;  // null when GPS noise is disabled
    std::unique_ptr<ObservationSchedule> gps_schedule_;  // null when GPS is disabled
    GpsSensor gps_sensor_;
    EncoderSensor encoder_;  // stateful; built from config.robot
    // Null when encoders are disabled: no encoder observations are recorded.
    std::unique_ptr<ObservationSchedule> encoder_schedule_;
    NoisySimulator simulator_;
    std::unique_ptr<StateEstimator> estimator_;  // null when the estimator is disabled
    std::vector<std::string> warnings_;
};

}  // namespace robot_simulator_state_estimation

#endif
