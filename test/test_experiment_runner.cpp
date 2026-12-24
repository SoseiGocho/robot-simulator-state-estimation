#include "robot_simulator_state_estimation/config.hpp"
#include "robot_simulator_state_estimation/experiment_runner.hpp"
#include "robot_simulator_state_estimation/integrator.hpp"
#include "robot_simulator_state_estimation/kinematics.hpp"
#include "robot_simulator_state_estimation/simulator.hpp"
#include "robot_simulator_state_estimation/type.hpp"

#include <cmath>
#include <cstddef>
#include <optional>
#include <string>

#include <gtest/gtest.h>

namespace rsse = robot_simulator_state_estimation;

// Deterministic trajectory + GPS observations (no noise, estimator off).
TEST(ExperimentRunnerTest, DeterministicTrajectoryAndObservations) {
    rsse::ExperimentConfig config;
    config.simulation.dt = 0.01;
    config.simulation.duration = 0.5;
    config.control = rsse::Control{1.0, 0.0};  // v=1, w=0, theta=0
    config.initial_state = rsse::State::Zero();
    config.process_noise.enabled = false;
    config.sensors.gps.enabled = true;
    config.sensors.gps.period = 0.1;
    config.sensors.gps.noise.enabled = false;
    config.estimator.enabled = false;
    rsse::ExperimentRunner runner(config);
    const rsse::ExperimentResult result = runner.run();
    // 51 軌道点 (t=0..0.5)、x = t、y = theta = 0
    ASSERT_EQ(result.trajectory.size(), 51u);
    for (std::size_t k = 0; k < result.trajectory.size(); ++k) {
        EXPECT_NEAR(result.trajectory[k].state[0], k * 0.01, 1e-9);
        EXPECT_DOUBLE_EQ(result.trajectory[k].state[1], 0.0);
        EXPECT_DOUBLE_EQ(result.trajectory[k].state[2], 0.0);
    }
    // GPS は t=0,0.1,...,0.5 の 6 観測、値は真位置
    ASSERT_EQ(result.observations.size(), 6u);
    for (std::size_t i = 0; i < result.observations.size(); ++i) {
        EXPECT_NEAR(result.observations[i].time, i * 0.1, 1e-9);
        EXPECT_NEAR(result.observations[i].observation[0], i * 0.1, 1e-9);
        EXPECT_DOUBLE_EQ(result.observations[i].observation[1], 0.0);
    }
    EXPECT_TRUE(result.estimates.empty());
    EXPECT_TRUE(result.warnings.empty());
}

// Reproducibility: same config + seed -> identical results (RNG owned by runner).
TEST(ExperimentRunnerTest, ReproducibleWithSameSeed) {
    rsse::ExperimentConfig config;
    config.simulation.duration = 0.5;
    config.process_noise.enabled = true;
    config.sensors.gps.noise.enabled = true;
    config.estimator.enabled = true;
    rsse::ExperimentRunner r1(config);
    rsse::ExperimentRunner r2(config);
    const auto a = r1.run();
    const auto b = r2.run();
    ASSERT_EQ(a.trajectory.size(), b.trajectory.size());
    for (std::size_t k = 0; k < a.trajectory.size(); ++k) {
        EXPECT_TRUE(a.trajectory[k].state.isApprox(b.trajectory[k].state, 0.0));
    }
    ASSERT_EQ(a.observations.size(), b.observations.size());
    ASSERT_EQ(a.estimates.size(), b.estimates.size());
    // Observations and estimates must match element-wise as well.
    for (std::size_t i = 0; i < a.observations.size(); ++i) {
        EXPECT_DOUBLE_EQ(a.observations[i].time, b.observations[i].time);
        EXPECT_TRUE(a.observations[i].observation.isApprox(b.observations[i].observation, 0.0));
    }
    for (std::size_t k = 0; k < a.estimates.size(); ++k) {
        EXPECT_DOUBLE_EQ(a.estimates[k].time, b.estimates[k].time);
        EXPECT_TRUE(a.estimates[k].estimate.isApprox(b.estimates[k].estimate, 0.0));
    }
}

// Estimator tracks truth with a consistent model and exact observations.
TEST(ExperimentRunnerTest, EstimatorTracksTruth) {
    // GPS 有効・ノイズ無効、推定器有効（Q=0・R=0・P0 大きめ）。
    rsse::ExperimentConfig config;
    config.simulation.dt = 0.01;
    config.simulation.duration = 1.0;
    config.control = rsse::Control{1.0, 0.0};  // straight line: theta stays 0
    config.initial_state = rsse::State::Zero();
    config.process_noise.enabled = false;
    config.sensors.gps.enabled = true;
    config.sensors.gps.period = 0.1;
    config.sensors.gps.noise.enabled = false;  // exact observations; R falls back to zero
    config.estimator.enabled = true;
    config.estimator.q_x = 0.0;
    config.estimator.q_y = 0.0;
    config.estimator.q_theta = 0.0;
    config.estimator.p0_x = 10.0;
    config.estimator.p0_y = 10.0;
    config.estimator.p0_theta = 10.0;

    rsse::ExperimentRunner runner(config);
    const rsse::ExperimentResult result = runner.run();

    // One estimate per step plus the initial one (duration / dt = 100).
    ASSERT_EQ(result.estimates.size(), 101u);
    ASSERT_EQ(result.trajectory.size(), 101u);
    // The straight-line motion model is exact, observations are exact, and
    // R = 0 makes every update snap the position onto the observation, so
    // only floating-point error remains.
    const rsse::State final_estimate = result.estimates.back().estimate;
    const rsse::State final_truth = result.trajectory.back().state;
    const double position_error = (final_estimate.head<2>() - final_truth.head<2>()).norm();
    EXPECT_LT(position_error, 1e-6);
    EXPECT_DOUBLE_EQ(final_estimate[2], final_truth[2]);
}

// GPS disabled + estimator on: runs without crash, no observations,
// finite dead-reckoning estimates.
TEST(ExperimentRunnerTest, GpsDisabledEstimatorOn) {
    rsse::ExperimentConfig config;
    config.simulation.dt = 0.01;
    config.simulation.duration = 0.5;
    config.control = rsse::Control{1.0, 0.2};
    config.sensors.gps.enabled = false;
    config.estimator.enabled = true;

    rsse::ExperimentRunner runner(config);
    const rsse::ExperimentResult result = runner.run();

    EXPECT_TRUE(result.observations.empty());
    ASSERT_EQ(result.estimates.size(), 51u);
    for (const rsse::EstimateSample& sample : result.estimates) {
        EXPECT_TRUE(sample.estimate.allFinite());
    }
    // No update ever arrives: the estimate starts at the initial state and
    // dead-reckons under predict alone.
    EXPECT_TRUE(result.estimates.front().estimate.isApprox(config.initial_state));
}

// Estimator disabled: estimates empty, trajectory/observations still produced.
TEST(ExperimentRunnerTest, EstimatorDisabled) {
    rsse::ExperimentConfig config;
    config.simulation.dt = 0.01;
    config.simulation.duration = 0.5;
    config.control = rsse::Control{1.0, 0.0};
    config.sensors.gps.enabled = true;
    config.sensors.gps.period = 0.1;
    config.sensors.gps.noise.enabled = false;
    config.estimator.enabled = false;

    rsse::ExperimentRunner runner(config);
    const rsse::ExperimentResult result = runner.run();

    ASSERT_EQ(result.trajectory.size(), 51u);
    ASSERT_EQ(result.observations.size(), 6u);
    EXPECT_TRUE(result.estimates.empty());
    EXPECT_TRUE(result.warnings.empty());
}

// Partial r_x/r_y surfaces a warning in the result (plumbing to warnings_).
TEST(ExperimentRunnerTest, PartialRWarningSurfaced) {
    rsse::ExperimentConfig config;
    config.simulation.duration = 0.5;
    config.estimator.enabled = true;
    config.estimator.r_x = 0.1;  // r_y left unset

    rsse::ExperimentRunner runner(config);
    const rsse::ExperimentResult result = runner.run();

    ASSERT_EQ(result.warnings.size(), 1u);
    EXPECT_NE(result.warnings[0].find("r_x"), std::string::npos);
    // The run still completes: the estimator falls back to the GPS noise
    // covariance and produces one estimate per step.
    ASSERT_EQ(result.trajectory.size(), 51u);
    ASSERT_EQ(result.estimates.size(), 51u);
}

// simulator.integrator = "euler" is wired through: the trajectory matches a
// manually Euler-stepped Simulator and differs from the Exact default.
TEST(ExperimentRunnerTest, SimulatorIntegratorEulerWiring) {
    rsse::ExperimentConfig config;
    config.simulation.dt = 0.5;
    config.simulation.duration = 1.0;
    config.control = rsse::Control{1.0, 0.2};  // omega != 0 distinguishes schemes
    config.process_noise.enabled = false;
    config.sensors.gps.enabled = false;
    config.estimator.enabled = false;
    config.simulation.integrator = "euler";

    rsse::ExperimentRunner runner(config);
    const rsse::ExperimentResult result = runner.run();

    rsse::Simulator euler_ref(config.simulation, config.initial_state,
                              std::make_unique<rsse::EulerIntegrator>(
                                  std::make_unique<rsse::UnicycleKinematics>()));
    rsse::Simulator exact_ref(config.simulation, config.initial_state);
    ASSERT_EQ(result.trajectory.size(), 3u);  // t = 0, 0.5, 1.0
    EXPECT_TRUE(result.trajectory[0].state.isApprox(config.initial_state, 1e-12));
    for (std::size_t k = 1; k < result.trajectory.size(); ++k) {
        euler_ref.step(config.control);
        exact_ref.step(config.control);
        EXPECT_TRUE(result.trajectory[k].state.isApprox(euler_ref.state(), 1e-12));
        EXPECT_FALSE(result.trajectory[k].state.isApprox(exact_ref.state(), 1e-12));
    }
}

// GPS composition must not affect the trajectory: with the estimator off the
// trajectory is simulator state only, so two runners with the same seed and
// the same process noise but different GPS noise types produce identical
// trajectories (Review Focus: changing the noise composition must not change
// the process-noise implementation).
TEST(ExperimentRunnerTest, GpsCompositionDoesNotAffectTrajectory) {
    rsse::ExperimentConfig config;
    config.simulation.seed = 7;
    config.simulation.dt = 0.01;
    config.simulation.duration = 0.5;
    config.control = rsse::Control{1.0, 0.0};
    config.initial_state = rsse::State::Zero();
    config.process_noise.enabled = true;
    config.sensors.gps.enabled = true;
    config.sensors.gps.period = 0.1;
    config.sensors.gps.noise.enabled = true;
    config.sensors.gps.noise.types = {"gaussian"};
    config.estimator.enabled = false;

    rsse::ExperimentRunner runner_gaussian(config);
    const rsse::ExperimentResult result_gaussian = runner_gaussian.run();

    config.sensors.gps.noise.types = {"gaussian", "spike"};
    rsse::ExperimentRunner runner_mixed(config);
    const rsse::ExperimentResult result_mixed = runner_mixed.run();

    ASSERT_EQ(result_gaussian.trajectory.size(), result_mixed.trajectory.size());
    for (std::size_t k = 0; k < result_gaussian.trajectory.size(); ++k) {
        EXPECT_TRUE(result_gaussian.trajectory[k].state.isApprox(
            result_mixed.trajectory[k].state, 0.0));
    }
}

// Default: the simulator integrator is Exact.
TEST(ExperimentRunnerTest, SimulatorIntegratorDefaultsToExact) {
    rsse::ExperimentConfig config;
    config.simulation.dt = 0.5;
    config.simulation.duration = 1.0;
    config.control = rsse::Control{1.0, 0.2};
    config.process_noise.enabled = false;
    config.sensors.gps.enabled = false;
    config.estimator.enabled = false;

    rsse::ExperimentRunner runner(config);
    const rsse::ExperimentResult result = runner.run();

    rsse::Simulator exact_ref(config.simulation, config.initial_state);
    ASSERT_EQ(result.trajectory.size(), 3u);
    EXPECT_TRUE(result.trajectory[0].state.isApprox(config.initial_state, 1e-12));
    for (std::size_t k = 1; k < result.trajectory.size(); ++k) {
        exact_ref.step(config.control);
        EXPECT_TRUE(result.trajectory[k].state.isApprox(exact_ref.state(), 1e-12));
    }
}

// Encoder enabled (default): encoder_observations is populated on the 0.02 s schedule,
// and the true trajectory / GPS / estimator outputs are unchanged vs. an encoder-disabled run.
TEST(ExperimentRunnerTest, EncoderObservationsRecordedAndOtherOutputsUnchanged) {
    rsse::ExperimentConfig on;   // encoders enabled (default); estimator as in existing tests
    rsse::ExperimentConfig off = on;
    off.sensors.encoders.enabled = false;
    const rsse::ExperimentResult r_on = rsse::ExperimentRunner(on).run();
    const rsse::ExperimentResult r_off = rsse::ExperimentRunner(off).run();
    EXPECT_FALSE(r_on.encoder_observations.empty());
    EXPECT_TRUE(r_off.encoder_observations.empty());
    // True trajectory, GPS observations, and estimates must be identical.
    ASSERT_EQ(r_on.trajectory.size(), r_off.trajectory.size());
    for (std::size_t i = 0; i < r_on.trajectory.size(); ++i) {
        EXPECT_DOUBLE_EQ(r_on.trajectory[i].time, r_off.trajectory[i].time);
        EXPECT_DOUBLE_EQ(r_on.trajectory[i].state[0], r_off.trajectory[i].state[0]);
        EXPECT_DOUBLE_EQ(r_on.trajectory[i].state[1], r_off.trajectory[i].state[1]);
        EXPECT_DOUBLE_EQ(r_on.trajectory[i].state[2], r_off.trajectory[i].state[2]);
    }
    EXPECT_EQ(r_on.observations.size(), r_off.observations.size());
    EXPECT_EQ(r_on.estimates.size(), r_off.estimates.size());
}

// First encoder sample at t = 0 is zero counts (no previous state yet).
TEST(ExperimentRunnerTest, FirstEncoderSampleIsZero) {
    rsse::ExperimentConfig config;  // encoders enabled (default)
    const rsse::ExperimentResult result = rsse::ExperimentRunner(config).run();
    ASSERT_FALSE(result.encoder_observations.empty());
    EXPECT_DOUBLE_EQ(result.encoder_observations.front().observation[0], 0.0);
    EXPECT_DOUBLE_EQ(result.encoder_observations.front().observation[1], 0.0);
}

// Encoder toggle with the estimator ON (Task 4 odometry fusion): the true
// trajectory and GPS observations are unchanged, but the estimates now differ
// — with encoders on the estimator predicts under the ZOH wheel-odometry
// velocity (starting at (0,0)), with encoders off under the commanded control.
// The pre-fusion invariant "encoder toggle never changes estimator output" no
// longer holds by design; the encoders-off run also surfaces a warning.
TEST(ExperimentRunnerTest, EncoderToggleChangesEstimatesWithOdometryFusion) {
    rsse::ExperimentConfig on;
    on.estimator.enabled = true;
    rsse::ExperimentConfig off = on;
    off.sensors.encoders.enabled = false;
    const rsse::ExperimentResult r_on = rsse::ExperimentRunner(on).run();
    const rsse::ExperimentResult r_off = rsse::ExperimentRunner(off).run();
    // Non-vacuous: the estimator is enabled, so both runs record estimates.
    ASSERT_FALSE(r_on.estimates.empty());
    ASSERT_FALSE(r_off.estimates.empty());
    // True trajectory identical.
    ASSERT_EQ(r_on.trajectory.size(), r_off.trajectory.size());
    for (std::size_t i = 0; i < r_on.trajectory.size(); ++i) {
        EXPECT_DOUBLE_EQ(r_on.trajectory[i].time, r_off.trajectory[i].time);
        EXPECT_DOUBLE_EQ(r_on.trajectory[i].state[0], r_off.trajectory[i].state[0]);
        EXPECT_DOUBLE_EQ(r_on.trajectory[i].state[1], r_off.trajectory[i].state[1]);
        EXPECT_DOUBLE_EQ(r_on.trajectory[i].state[2], r_off.trajectory[i].state[2]);
    }
    // GPS observations identical (time and values).
    ASSERT_EQ(r_on.observations.size(), r_off.observations.size());
    for (std::size_t i = 0; i < r_on.observations.size(); ++i) {
        EXPECT_DOUBLE_EQ(r_on.observations[i].time, r_off.observations[i].time);
        EXPECT_DOUBLE_EQ(r_on.observations[i].observation[0],
                         r_off.observations[i].observation[0]);
        EXPECT_DOUBLE_EQ(r_on.observations[i].observation[1],
                         r_off.observations[i].observation[1]);
    }
    // Estimates differ: at t = dt the encoders-on run predicts under (0,0)
    // (initial odometry velocity) while the encoders-off run predicts under
    // the commanded control.
    ASSERT_EQ(r_on.estimates.size(), r_off.estimates.size());
    EXPECT_FALSE(r_on.estimates[1].estimate.isApprox(r_off.estimates[1].estimate, 0.0));
    // The encoders-off run warns; the encoders-on run does not.
    EXPECT_TRUE(r_on.warnings.empty());
    ASSERT_EQ(r_off.warnings.size(), 1u);
}

// Initial odometry velocity is zero: with encoders on, the first predict uses
// control (0,0), so estimates[1] (t = dt) stays at initial_state. With encoders
// off, predict uses config_.control, so estimates[1] moves. The difference proves
// the odometry path is active.
TEST(ExperimentRunnerTest, InitialOdometryVelocityIsZero) {
    rsse::ExperimentConfig on;   // encoders on (default), estimator on
    on.estimator.enabled = true;
    on.sensors.gps.noise.enabled = false;  // deterministic GPS snaps
    rsse::ExperimentConfig off = on;
    off.sensors.encoders.enabled = false;

    const rsse::ExperimentResult r_on = rsse::ExperimentRunner(on).run();
    const rsse::ExperimentResult r_off = rsse::ExperimentRunner(off).run();

    // encoders on: first predict uses (0,0) -> estimate stays at initial_state.
    EXPECT_NEAR(r_on.estimates[1].estimate[0], on.initial_state[0], 1e-9);
    EXPECT_NEAR(r_on.estimates[1].estimate[1], on.initial_state[1], 1e-9);
    // encoders off: first predict uses config_.control -> estimate moves.
    const double moved = std::abs(r_off.estimates[1].estimate[0] - on.initial_state[0]);
    EXPECT_GE(moved, 0.005);
}

// Pure-odometry dead reckoning when GPS is disabled: observations empty,
// estimates still produced, and the initial (0,0) transient persists
// (no GPS correction), so final error is bounded but nonzero.
TEST(ExperimentRunnerTest, PureOdometryDeadReckoningWhenGpsDisabled) {
    rsse::ExperimentConfig config;  // encoders on (default)
    config.estimator.enabled = true;
    config.sensors.gps.enabled = false;
    const rsse::ExperimentResult result = rsse::ExperimentRunner(config).run();

    EXPECT_TRUE(result.observations.empty());
    const std::size_t n_steps = std::lround(
        *config.simulation.duration / config.simulation.dt);
    EXPECT_EQ(result.estimates.size(), n_steps + 1);
    // Final estimate is close to truth but not exact (initial transient remains).
    const double err = (result.estimates.back().estimate.head<2>()
                        - result.trajectory.back().state.head<2>()).norm();
    EXPECT_GT(err, 1e-3);
    EXPECT_LT(err, 1.0);
}

// Estimator enabled without encoders: a warning is surfaced and the run completes
// using the commanded control for prediction.
TEST(ExperimentRunnerTest, WarnsWhenEstimatorEnabledWithoutEncoders) {
    rsse::ExperimentConfig config;  // estimator on, encoders off
    config.estimator.enabled = true;
    config.sensors.encoders.enabled = false;
    const rsse::ExperimentResult result = rsse::ExperimentRunner(config).run();

    ASSERT_EQ(result.warnings.size(), 1u);
    EXPECT_NE(result.warnings[0].find("encoders"), std::string::npos);
    EXPECT_FALSE(result.estimates.empty());
}

// run() は bounded を要求する: duration 未設定なら投げる。
TEST(ExperimentRunnerTest, RunThrowsWhenDurationUnset) {
    rsse::ExperimentConfig config;
    config.simulation.duration = std::nullopt;
    rsse::ExperimentRunner runner(config);
    EXPECT_THROW(runner.run(), std::invalid_argument);
}

// reset() returns the t = 0 frame: initial state plus the t = 0
// observations (due(0.0) is always true).
TEST(ExperimentRunnerTest, ResetReturnsInitialFrameAtT0) {
    rsse::ExperimentConfig config;  // encoders on (default)
    config.estimator.enabled = true;
    config.simulation.dt = 0.01;
    config.simulation.duration = 0.5;
    config.sensors.gps.period = 0.1;
    config.process_noise.enabled = false;
    config.sensors.gps.noise.enabled = false;
    config.initial_state = rsse::State{1.0, 2.0, 0.3};
    const rsse::StepFrame frame = rsse::ExperimentRunner(config).reset(config);

    EXPECT_DOUBLE_EQ(frame.time, 0.0);
    EXPECT_TRUE(frame.true_state.isApprox(config.initial_state));
    ASSERT_TRUE(frame.estimate.has_value());
    ASSERT_TRUE(frame.covariance.has_value());
    ASSERT_TRUE(frame.gps_observation.has_value());   // t = 0 is always due
    ASSERT_TRUE(frame.encoder_ticks.has_value());
}

// Disabled blocks are nullopt: estimator off -> estimate/covariance,
// GPS off -> gps_observation, encoders off -> encoder_ticks.
TEST(ExperimentRunnerTest, ResetFrameOmitsDisabledBlocks) {
    rsse::ExperimentConfig config;
    config.estimator.enabled = false;
    config.sensors.gps.enabled = false;
    config.sensors.encoders.enabled = false;
    const rsse::StepFrame frame = rsse::ExperimentRunner(config).reset(config);
    EXPECT_FALSE(frame.estimate.has_value());
    EXPECT_FALSE(frame.covariance.has_value());
    EXPECT_FALSE(frame.gps_observation.has_value());
    EXPECT_FALSE(frame.encoder_ticks.has_value());
}

// reset() with a different config starts a new scenario (the frame reflects
// the new initial state; components are rebuilt and the RNG re-seeded).
TEST(ExperimentRunnerTest, ResetWithDifferentConfigStartsNewScenario) {
    rsse::ExperimentConfig a;
    rsse::ExperimentConfig b;
    b.initial_state = rsse::State{5.0, -1.0, 0.0};
    rsse::ExperimentRunner runner(a);
    runner.reset(a);
    const rsse::StepFrame frame = runner.reset(b);
    EXPECT_TRUE(frame.true_state.isApprox(b.initial_state));
}

// reset() clears the accumulation: after run(), reset() leaves result()
// with only the t = 0 entries.
TEST(ExperimentRunnerTest, ResetClearsAccumulation) {
    rsse::ExperimentConfig config;
    config.estimator.enabled = true;  // explicitly enabled (default is off)
    rsse::ExperimentRunner runner(config);
    runner.run();
    runner.reset(config);
    const rsse::ExperimentResult r = runner.result();
    EXPECT_EQ(r.trajectory.size(), 1u);
    EXPECT_DOUBLE_EQ(r.trajectory[0].time, 0.0);
    EXPECT_EQ(r.estimates.size(), 1u);
}

// step() before reset() is a logic error (builder decision 8).
TEST(ExperimentRunnerTest, StepThrowsBeforeReset) {
    rsse::ExperimentConfig config;
    rsse::ExperimentRunner runner(config);
    EXPECT_THROW(runner.step(rsse::Control{1.0, 0.0}), std::logic_error);
}

// Bounded: dt = 0.01, duration = 0.5 -> n_steps = 50. reset() + 50 steps
// all return frames (frame.time == k * dt); step 51 returns nullopt.
TEST(ExperimentRunnerTest, BoundedStepReturnsNulloptAtEnd) {
    rsse::ExperimentConfig config;
    config.simulation.dt = 0.01;
    config.simulation.duration = 0.5;
    rsse::ExperimentRunner runner(config);
    runner.reset(config);
    for (long k = 1; k <= 50; ++k) {
        const std::optional<rsse::StepFrame> frame = runner.step(rsse::Control{1.0, 0.0});
        ASSERT_TRUE(frame.has_value());
        EXPECT_DOUBLE_EQ(frame->time, k * 0.01);
    }
    EXPECT_FALSE(runner.step(rsse::Control{1.0, 0.0}).has_value());
}

// Unbounded: duration = nullopt -> 1000 steps all return frames; the
// accumulation is t = 0 plus 1000 steps.
TEST(ExperimentRunnerTest, UnboundedStepNeverEnds) {
    rsse::ExperimentConfig config;
    config.simulation.duration = std::nullopt;
    rsse::ExperimentRunner runner(config);
    runner.reset(config);
    for (int i = 0; i < 1000; ++i) {
        ASSERT_TRUE(runner.step(rsse::Control{1.0, 0.0}).has_value());
    }
    EXPECT_EQ(runner.result().trajectory.size(), 1001u);
}

// Time-varying control (decision 3): v = 1 for 10 steps, then v = -1 for
// 10 steps -> x rises then falls (the second command reverses the motion).
TEST(ExperimentRunnerTest, TimeVaryingControlAffectsTrajectory) {
    rsse::ExperimentConfig config;
    config.simulation.dt = 0.01;
    config.simulation.duration = 0.5;
    config.control = rsse::Control{1.0, 0.0};
    rsse::ExperimentRunner runner(config);
    runner.reset(config);
    double peak_x = 0.0;
    for (int i = 0; i < 10; ++i) { peak_x = runner.step(rsse::Control{1.0, 0.0})->true_state[0]; }
    double end_x = 0.0;
    for (int i = 0; i < 10; ++i) { end_x = runner.step(rsse::Control{-1.0, 0.0})->true_state[0]; }
    EXPECT_GT(peak_x, 0.05);   // v = 1 over 0.1 s gives about +0.1
    EXPECT_LT(end_x, peak_x);  // v = -1 takes effect: x descends
}

// Determinism (Review Focus "reset determinism"): with a fixed control,
// reset(config) + n_steps steps yields a result() that matches run()'s
// result() element by element exactly.
TEST(ExperimentRunnerTest, StepSequenceMatchesRun) {
    rsse::ExperimentConfig config;  // GPS on, noise off, estimator off (pure determinism check)
    config.sensors.gps.noise.enabled = false;
    config.process_noise.enabled = false;
    const rsse::ExperimentResult expected = rsse::ExperimentRunner(config).run();

    rsse::ExperimentRunner runner(config);
    runner.reset(config);
    const long n_steps = std::lround(*config.simulation.duration / config.simulation.dt);
    for (long k = 0; k < n_steps; ++k) {
        ASSERT_TRUE(runner.step(config.control).has_value());
    }
    const rsse::ExperimentResult actual = runner.result();
    ASSERT_EQ(actual.trajectory.size(), expected.trajectory.size());
    for (std::size_t i = 0; i < expected.trajectory.size(); ++i) {
        EXPECT_DOUBLE_EQ(actual.trajectory[i].time, expected.trajectory[i].time);
        EXPECT_TRUE(actual.trajectory[i].state.isApprox(expected.trajectory[i].state));
    }
    ASSERT_EQ(actual.observations.size(), expected.observations.size());
    for (std::size_t i = 0; i < expected.observations.size(); ++i) {
        EXPECT_TRUE(actual.observations[i].observation.isApprox(expected.observations[i].observation));
    }
}

// Fusion enabled (estimator + encoders + GPS, noise off, fixed control):
// the result() of a reset() + step() sequence matches run()'s result()
// element by element — proving the ZOH odometry_control_ prediction path
// behaves identically through the shared advance() (Review Focus: the
// estimator prediction control branch, commanded vs measured).
TEST(ExperimentRunnerTest, FusionStepSequenceMatchesRun) {
    rsse::ExperimentConfig config;  // encoders on (default)
    config.estimator.enabled = true;
    config.process_noise.enabled = false;
    config.sensors.gps.noise.enabled = false;
    const rsse::ExperimentResult expected = rsse::ExperimentRunner(config).run();

    rsse::ExperimentRunner runner(config);
    runner.reset(config);
    const long n_steps = std::lround(*config.simulation.duration / config.simulation.dt);
    for (long k = 0; k < n_steps; ++k) {
        ASSERT_TRUE(runner.step(config.control).has_value());
    }
    const rsse::ExperimentResult actual = runner.result();
    EXPECT_EQ(actual.warnings, expected.warnings);
    ASSERT_EQ(actual.trajectory.size(), expected.trajectory.size());
    for (std::size_t i = 0; i < expected.trajectory.size(); ++i) {
        EXPECT_DOUBLE_EQ(actual.trajectory[i].time, expected.trajectory[i].time);
        EXPECT_TRUE(actual.trajectory[i].state.isApprox(expected.trajectory[i].state));
    }
    ASSERT_EQ(actual.observations.size(), expected.observations.size());
    for (std::size_t i = 0; i < expected.observations.size(); ++i) {
        EXPECT_DOUBLE_EQ(actual.observations[i].time, expected.observations[i].time);
        EXPECT_TRUE(actual.observations[i].observation.isApprox(expected.observations[i].observation));
    }
    ASSERT_EQ(actual.encoder_observations.size(), expected.encoder_observations.size());
    for (std::size_t i = 0; i < expected.encoder_observations.size(); ++i) {
        EXPECT_DOUBLE_EQ(actual.encoder_observations[i].time, expected.encoder_observations[i].time);
        EXPECT_TRUE(actual.encoder_observations[i].observation.isApprox(expected.encoder_observations[i].observation));
    }
    ASSERT_EQ(actual.estimates.size(), expected.estimates.size());
    for (std::size_t i = 0; i < expected.estimates.size(); ++i) {
        EXPECT_DOUBLE_EQ(actual.estimates[i].time, expected.estimates[i].time);
        EXPECT_TRUE(actual.estimates[i].estimate.isApprox(expected.estimates[i].estimate));
    }
}

// Fusion disabled (estimator on, encoders off): equivalence of the
// commanded-control prediction branch; the "encoders are disabled"
// warning must match as well.
TEST(ExperimentRunnerTest, NoFusionStepSequenceMatchesRun) {
    rsse::ExperimentConfig config;
    config.estimator.enabled = true;
    config.sensors.encoders.enabled = false;
    config.process_noise.enabled = false;
    config.sensors.gps.noise.enabled = false;
    const rsse::ExperimentResult expected = rsse::ExperimentRunner(config).run();

    rsse::ExperimentRunner runner(config);
    runner.reset(config);
    const long n_steps = std::lround(*config.simulation.duration / config.simulation.dt);
    for (long k = 0; k < n_steps; ++k) {
        ASSERT_TRUE(runner.step(config.control).has_value());
    }
    const rsse::ExperimentResult actual = runner.result();
    EXPECT_EQ(actual.warnings, expected.warnings);
    ASSERT_EQ(actual.trajectory.size(), expected.trajectory.size());
    for (std::size_t i = 0; i < expected.trajectory.size(); ++i) {
        EXPECT_DOUBLE_EQ(actual.trajectory[i].time, expected.trajectory[i].time);
        EXPECT_TRUE(actual.trajectory[i].state.isApprox(expected.trajectory[i].state));
    }
    ASSERT_EQ(actual.observations.size(), expected.observations.size());
    for (std::size_t i = 0; i < expected.observations.size(); ++i) {
        EXPECT_DOUBLE_EQ(actual.observations[i].time, expected.observations[i].time);
        EXPECT_TRUE(actual.observations[i].observation.isApprox(expected.observations[i].observation));
    }
    // Encoders disabled on both sides: both vectors are empty.
    ASSERT_EQ(actual.encoder_observations.size(), expected.encoder_observations.size());
    ASSERT_EQ(actual.estimates.size(), expected.estimates.size());
    for (std::size_t i = 0; i < expected.estimates.size(); ++i) {
        EXPECT_DOUBLE_EQ(actual.estimates[i].time, expected.estimates[i].time);
        EXPECT_TRUE(actual.estimates[i].estimate.isApprox(expected.estimates[i].estimate));
    }
}

// reset() は dt をガードする: dt <= 0 なら std::invalid_argument を投げる。
TEST(ExperimentRunnerTest, ResetThrowsWhenDtNonPositive) {
    rsse::ExperimentConfig config;  // 既定は有効
    config.simulation.dt = 0.0;
    rsse::ExperimentRunner runner(config);
    EXPECT_THROW(runner.reset(config), std::invalid_argument);
}
