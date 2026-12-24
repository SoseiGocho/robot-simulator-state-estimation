#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_EXPERIMENT_RUNNER_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_EXPERIMENT_RUNNER_HPP

#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>
#include <stdexcept>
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
#include "robot_simulator_state_estimation/odometry.hpp"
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
    // Encoder tick increments (log-only for the observation path: never fed
    // to the estimator update; when odometry fusion is active they drive the
    // estimator's prediction control via Odometry, see ExperimentRunner).
    std::vector<EncoderSample> encoder_observations;
    std::vector<EstimateSample> estimates;
    std::vector<std::string> warnings;
};

// One simulation frame for interactive (step-based) use: the time, the true
// state, the estimate block, and any sensor observations recorded at this
// frame's time. reset() returns the t = 0 frame; step() returns one frame
// per advanced step (nullopt at the end of a bounded run).
struct StepFrame {
    double time = 0.0;
    State true_state = State::Zero();
    // Estimate block: populated only when the estimator is enabled (both
    // nullopt when it is disabled).
    std::optional<State> estimate;
    std::optional<Eigen::Matrix3d> covariance;  // type of StateEstimator::covariance()
    // Only the sensor values observed at this frame's time (nullopt if none).
    std::optional<Observation> gps_observation;
    std::optional<Observation> encoder_ticks;  // EncoderSample.observation (ticks)
};

// Runs one experiment: simulates the true trajectory, records GPS
// observations whenever the schedule says due, records encoder tick
// observations on the encoder schedule, and (when enabled) runs the state
// estimator alongside. The loop mirrors the CLI's main(): the estimator
// predicts under the control input, the simulator steps, and an observation
// is computed at every scheduled time from the (perturbed) true state and
// fed to both the observation log and the estimator update.
//
// Odometry fusion (automatic, no config key): when the estimator and the
// encoders are both enabled, each encoder sample is converted to a body
// velocity (v, omega) over the actual elapsed time and held (ZOH) as the
// estimator's prediction control, starting from (0,0); the encoder-
// quantization velocity covariance enters Q via the filter's control
// covariance. Encoder ticks never reach the estimator update — GPS remains
// the only update source. With encoders disabled and the estimator enabled,
// prediction falls back to the commanded control and a warning is recorded.
// With GPS disabled the estimator becomes a pure-odometry dead reckoner.
//
// The runner is re-runnable: run() re-initializes every component and
// clears all accumulated state, so repeated calls start fresh experiments.
// Interactive use goes through reset(config) — which rebuilds everything
// and returns the t = 0 StepFrame — and step(control), which advances one
// dt and returns that step's frame (nullopt at the end of a bounded run;
// frames forever when duration is unbounded). result() returns the
// accumulated data on demand (it copies all vectors — see its own note;
// intended for terminal/metrics retrieval, not per-frame polling).
// step() always advances exactly one dt:
// wall-clock synchronization is the caller's responsibility (the WebUI
// accumulates real elapsed time and calls step() whenever it reaches dt),
// which keeps the C++ side fixed-time stepping and deterministic.
//
// Not copyable or movable: the members include unique_ptrs, and the
// NoisySimulator holds a non-owning pointer to rng_streams_, which must
// outlive it.
class ExperimentRunner {
public:
    // Stores `config`; every component is built by initialize() during
    // run() or reset().
    explicit ExperimentRunner(const ExperimentConfig& config) : config_(config) {}

    ExperimentRunner(const ExperimentRunner&) = delete;
    ExperimentRunner& operator=(const ExperimentRunner&) = delete;
    ExperimentRunner(ExperimentRunner&&) = delete;
    ExperimentRunner& operator=(ExperimentRunner&&) = delete;

    // Runs the experiment once and returns all recorded data. All randomness
    // is owned by this runner and seeded from config.simulation.seed, so two
    // runners built from the same config produce identical results.
    ExperimentResult run() {
        if (!config_.simulation.duration.has_value()) {
            throw std::invalid_argument(
                "run() requires a bounded simulation: set simulation.duration");
        }
        initialize(config_);
        const long n_steps = static_cast<long>(
            std::lround(*config_.simulation.duration / config_.simulation.dt));
        for (long k = 0; k < n_steps; ++k) {
            advance(config_.control);
        }
        return result();
    }

    // Rebuilds every component and all accumulated state from `config` and
    // returns the t = 0 frame: the initial state plus any observations due
    // at t = 0 (the schedules are always due at time 0). Determinism: the
    // same config always yields the same experiment (the RNG is re-seeded
    // from config.simulation.seed); a different config starts a new
    // scenario. Throws whatever the component factories throw for invalid
    // settings, and std::invalid_argument when config.simulation.dt <= 0
    // (initialize() guards it; validate_experiment_config enforces the same
    // on the CLI path).
    StepFrame reset(const ExperimentConfig& config) {
        return initialize(config);
    }

    // Advances the simulation by one dt under `control` and returns the
    // resulting StepFrame. Bounded runs (simulation.duration set) return
    // nullopt once the end is reached (done signal); unbounded runs
    // (duration = nullopt) supply frames indefinitely — stopping is the
    // caller's responsibility. Throws std::logic_error when called before
    // reset() (or run()). The control drives the simulator; when odometry
    // fusion is active the estimator predicts under the measured odometry
    // velocity instead of the commanded control. Wall-clock synchronization
    // is the caller's responsibility: step() always advances exactly one dt
    // (fixed-time stepping keeps the C++ side deterministic).
    std::optional<StepFrame> step(const Control& control) {
        if (!simulator_.has_value()) {
            throw std::logic_error("step() requires reset() first");
        }
        if (config_.simulation.duration.has_value()) {
            const long n_steps = static_cast<long>(
                std::lround(*config_.simulation.duration / config_.simulation.dt));
            if (static_cast<long>(step_count_) >= n_steps) {
                return std::nullopt;
            }
        }
        return advance(control);
    }

    // Returns everything accumulated so far (trajectory, observations,
    // encoder samples, estimates, warnings) as an ExperimentResult, e.g.
    // for metrics after interactive stepping. Safe to call before any
    // initialization: the vectors are simply empty. Note: this copies all
    // accumulated vectors (O(n)); it is intended for terminal/metrics
    // retrieval, not per-frame polling.
    ExperimentResult result() const {
        ExperimentResult result;
        result.trajectory = trajectory_;
        result.observations = observations_;
        result.encoder_observations = encoder_observations_;
        result.estimates = estimates_;
        result.warnings = warnings_;
        return result;
    }

private:
    // Builds every component from `config`: the process-noise model (when
    // enabled), the GPS schedule and noise model (when GPS is enabled), the
    // encoder sensor and schedule (from config.robot; schedule only when
    // encoders are enabled), the odometry converter (when encoders are
    // enabled), and the state estimator (when enabled). The estimator's
    // observation covariance R is derived via derive_observation_covariance;
    // a warning about a partially specified r_x / r_y is stored in the
    // result's warnings. When the estimator and the encoders are both
    // enabled, the control-noise covariance Sigma_u = (T/dt) * Sigma_v
    // (ZOH hold-bias correction of the odometry velocity covariance) is
    // passed to the estimator; when the estimator is enabled without
    // encoders, a warning is stored instead. Throws whatever the underlying
    // factories throw for invalid settings. Also resets all accumulated
    // state, so the runner can be re-run from scratch. Returns the t = 0
    // StepFrame (initial state plus any observations due at t = 0).
    StepFrame initialize(const ExperimentConfig& config) {
        if (!(config.simulation.dt > 0.0)) {
            throw std::invalid_argument("simulator.dt must be positive");
        }
        config_ = config;
        trajectory_.clear();
        observations_.clear();
        encoder_observations_.clear();
        estimates_.clear();
        warnings_.clear();
        step_count_ = 0;
        last_encoder_time_.reset();
        odometry_control_ = Control::Zero();

        // Destroy the dependents before rebuilding their dependencies:
        // NoisySimulator holds a non-owning pointer to rng_streams_.
        estimator_.reset();
        odometry_.reset();
        simulator_.reset();
        rng_streams_.emplace(config.simulation.seed);

        gps_noise_ = config.sensors.gps.enabled && config.sensors.gps.noise.enabled
                         ? create_noise_model(config.sensors.gps.noise)
                         : nullptr;
        gps_schedule_ = config.sensors.gps.enabled
                            ? std::make_unique<ObservationSchedule>(config.sensors.gps.period)
                            : nullptr;
        encoder_.emplace(config.robot);
        encoder_schedule_ = config.sensors.encoders.enabled
                                ? std::make_unique<ObservationSchedule>(
                                      config.sensors.encoders.period)
                                : nullptr;
        simulator_.emplace(config.simulation, config.initial_state,
                           config.process_noise.enabled
                               ? create_process_noise_model(config.process_noise)
                               : nullptr,
                           *rng_streams_,
                           create_integrator(config.simulation.integrator,
                                             std::make_unique<UnicycleKinematics>()));
        if (config_.sensors.encoders.enabled) {
            odometry_ = std::make_unique<Odometry>(config_.robot,
                                                   config_.sensors.encoders.period);
        }
        if (config_.estimator.enabled) {
            std::string warning;
            const Eigen::Matrix2d R =
                derive_observation_covariance(config_.estimator, gps_noise_.get(), warning);
            if (!warning.empty()) {
                warnings_.push_back(warning);
            }
            if (odometry_) {
                // ZOH hold-bias correction: each odometry velocity is held
                // for one simulation step but derived over the encoder
                // period T, so the quantization covariance is scaled by
                // T/dt; dropping the factor would make Q too small by dt/T.
                const Eigen::Matrix2d sigma_u =
                    (config_.sensors.encoders.period / config_.simulation.dt) *
                    odometry_->velocity_covariance();
                estimator_ = create_state_estimator(config_.estimator, config_.initial_state,
                                                    R, sigma_u);
            } else {
                warnings_.push_back(
                    "estimator is enabled but encoders are disabled; prediction "
                    "uses the commanded control instead of wheel odometry.");
                estimator_ = create_state_estimator(config_.estimator, config_.initial_state,
                                                    R);
            }
        }

        if (config.simulation.duration.has_value()) {
            const long n_steps = static_cast<long>(
                std::lround(*config.simulation.duration / config.simulation.dt));
            trajectory_.reserve(static_cast<std::size_t>(n_steps) + 1);
            if (estimator_) {
                estimates_.reserve(static_cast<std::size_t>(n_steps) + 1);
            }
        }

        trajectory_.push_back({0.0, simulator_->state()});
        std::optional<Observation> gps_observation;
        if (gps_schedule_ && gps_schedule_->due(0.0)) {
            const Observation obs = compute_observation();
            observations_.push_back({0.0, obs});
            gps_observation = obs;
            if (estimator_) {
                estimator_->update(obs);
            }
        }
        std::optional<Observation> encoder_ticks;
        if (encoder_schedule_ && encoder_schedule_->due(0.0)) {
            encoder_ticks = record_encoder_observation(0.0);
        }
        if (estimator_) {
            estimates_.push_back({0.0, estimator_->state()});
        }

        StepFrame frame;
        frame.time = 0.0;
        frame.true_state = simulator_->state();
        if (estimator_) {
            frame.estimate = estimator_->state();
            frame.covariance = estimator_->covariance();
        }
        frame.gps_observation = gps_observation;
        frame.encoder_ticks = encoder_ticks;
        return frame;
    }

    // Advances the simulation by one dt under `control` and appends the
    // trajectory point, any due observations, and the estimate. Returns the
    // StepFrame for this step (same structure as reset()'s t = 0 frame);
    // run() ignores it.
    StepFrame advance(const Control& control) {
        if (estimator_) {
            // Odometry fusion: with encoders enabled the estimator
            // predicts under the ZOH wheel-odometry velocity; otherwise
            // under the commanded control.
            estimator_->predict(odometry_ ? odometry_control_ : control,
                                config_.simulation.dt);
        }
        simulator_->step(control);
        ++step_count_;
        const double time = static_cast<double>(step_count_) * config_.simulation.dt;
        trajectory_.push_back({time, simulator_->state()});
        std::optional<Observation> gps_observation;
        if (gps_schedule_ && gps_schedule_->due(time)) {
            const Observation obs = compute_observation();
            observations_.push_back({time, obs});
            gps_observation = obs;
            if (estimator_) {
                estimator_->update(obs);
            }
        }
        std::optional<Observation> encoder_ticks;
        if (encoder_schedule_ && encoder_schedule_->due(time)) {
            encoder_ticks = record_encoder_observation(time);
        }
        if (estimator_) {
            estimates_.push_back({time, estimator_->state()});
        }
        StepFrame frame;
        frame.time = time;
        frame.true_state = simulator_->state();
        if (estimator_) {
            frame.estimate = estimator_->state();
            frame.covariance = estimator_->covariance();
        }
        frame.gps_observation = gps_observation;
        frame.encoder_ticks = encoder_ticks;
        return frame;
    }

    // Compute an observation at the current (perturbed) simulator state
    // (with noise if configured). Called at t = 0 and whenever the
    // schedule says due; the result feeds both the observation log and
    // the estimator update.
    Observation compute_observation() {
        Observation obs = gps_sensor_.observe(simulator_->state());
        if (gps_noise_) {
            obs = gps_noise_->apply(obs, *rng_streams_);
        }
        return obs;
    }

    // Record an encoder sample and (when odometry fusion is active)
    // refresh the ZOH prediction control from the ticks accumulated
    // since the previous sample. Encoder ticks never reach the
    // estimator update — GPS remains the only update source. Returns
    // the recorded tick increments.
    Observation record_encoder_observation(double time) {
        const Observation ticks = encoder_->observe(simulator_->state());
        encoder_observations_.push_back({time, ticks});
        // The first sample (t = 0) has no previous time: leave
        // odometry_control_ at (0,0) — the initial-velocity requirement
        // (to_velocity throws on elapsed = 0).
        if (last_encoder_time_.has_value()) {
            odometry_control_ =
                odometry_->to_velocity(ticks, time - *last_encoder_time_);
        }
        last_encoder_time_ = time;
        return ticks;
    }

    ExperimentConfig config_;
    // Declared before simulator_ on purpose: NoisySimulator holds a
    // non-owning pointer to rng_streams_ and must not outlive it. Seeded
    // from the experiment seed; realized noise values change relative to
    // pre-RngStreams runs (ADR 2026-12-19, Decision 5).
    std::optional<RngStreams> rng_streams_;
    std::unique_ptr<NoiseModel> gps_noise_;  // null when GPS noise is disabled
    std::unique_ptr<ObservationSchedule> gps_schedule_;  // null when GPS is disabled
    GpsSensor gps_sensor_;
    std::optional<EncoderSensor> encoder_;  // stateful; built from config.robot
    // Null when encoders are disabled: no encoder observations are recorded.
    std::unique_ptr<ObservationSchedule> encoder_schedule_;
    // Wheel-odometry converter (ticks -> body velocity); non-null only when
    // encoders are enabled. Its held velocity is the estimator's prediction
    // control when odometry fusion is active — never an update observation.
    std::unique_ptr<Odometry> odometry_;
    // ZOH-held odometry velocity (v, omega) used as the estimator's
    // prediction control; starts at (0,0) (initial-velocity requirement).
    Control odometry_control_ = Control::Zero();
    // Simulation time of the last recorded encoder sample; empty before the
    // first one.
    std::optional<double> last_encoder_time_;
    std::optional<NoisySimulator> simulator_;
    std::unique_ptr<StateEstimator> estimator_;  // null when the estimator is disabled
    std::vector<std::string> warnings_;
    // Accumulated by initialize() (t = 0) and advance() (each step); run()
    // and result() assemble these into the ExperimentResult they return.
    std::vector<TrajectoryPoint> trajectory_;
    std::vector<ObservationSample> observations_;
    std::vector<EncoderSample> encoder_observations_;
    std::vector<EstimateSample> estimates_;
    // Steps advanced since the last initialize(); drives the time stamps.
    std::size_t step_count_ = 0;
};

}  // namespace robot_simulator_state_estimation

#endif
