#include "robot_simulator_state_estimation/integrator.hpp"
#include "robot_simulator_state_estimation/kinematics.hpp"
#include "robot_simulator_state_estimation/noisy_simulator.hpp"
#include "robot_simulator_state_estimation/process_noise.hpp"
#include "robot_simulator_state_estimation/rng_streams.hpp"
#include "robot_simulator_state_estimation/simulator.hpp"
#include "robot_simulator_state_estimation/type.hpp"

#include <cmath>
#include <memory>
#include <random>

#include <gtest/gtest.h>

namespace rsse = robot_simulator_state_estimation;

namespace {

constexpr double kTol = 1e-12;
constexpr double kPi = 3.14159265358979323846;

}  // namespace

// With a null process noise model, NoisySimulator matches Simulator exactly.
TEST(NoisySimulatorTest, NullNoiseMatchesSimulator) {
    const rsse::SimulationConfig sim_cfg;  // dt=0.01, duration=10, seed=42
    rsse::Simulator ref(sim_cfg);
    rsse::RngStreams streams(42);
    rsse::NoisySimulator noisy(sim_cfg, rsse::State::Zero(), nullptr, streams);
    const rsse::Control u{1.0, 0.2};
    for (int k = 0; k < 100; ++k) {
        ref.step(u);
        noisy.step(u);
        EXPECT_TRUE(noisy.state().isApprox(ref.state(), kTol));
    }
}

// Process noise perturbs the state and feeds back: two runs with the same
// seed agree, and the trajectory drifts away from the deterministic one.
TEST(NoisySimulatorTest, NoiseIsReproducibleAndPerturbs) {
    const rsse::SimulationConfig sim_cfg;
    const rsse::Control u{1.0, 0.2};

    rsse::Simulator ref(sim_cfg);
    rsse::RngStreams streams_a(42);
    rsse::NoisySimulator noisy_a(sim_cfg, rsse::State::Zero(),
                                 std::make_unique<rsse::GaussianProcessNoise>(0.5, 0.5, 0.5),
                                 streams_a);
    rsse::RngStreams streams_b(42);
    rsse::NoisySimulator noisy_b(sim_cfg, rsse::State::Zero(),
                                 std::make_unique<rsse::GaussianProcessNoise>(0.5, 0.5, 0.5),
                                 streams_b);

    bool differs_from_deterministic = false;
    for (int k = 0; k < 100; ++k) {
        ref.step(u);
        noisy_a.step(u);
        noisy_b.step(u);
        EXPECT_TRUE(noisy_a.state().isApprox(noisy_b.state(), kTol));
        if (!noisy_a.state().isApprox(ref.state(), kTol)) {
            differs_from_deterministic = true;
        }
    }
    EXPECT_TRUE(differs_from_deterministic);
}

// Theta stays wrapped into [-pi, pi] even when process noise pushes it past.
TEST(NoisySimulatorTest, ThetaStaysWrapped) {
    const rsse::SimulationConfig sim_cfg;  // dt=0.01
    rsse::RngStreams streams(42);
    // A large sigma_theta makes theta jump past +-pi frequently.
    rsse::NoisySimulator noisy(sim_cfg, rsse::State::Zero(),
                               std::make_unique<rsse::GaussianProcessNoise>(0.0, 0.0, 5.0),
                               streams);
    const rsse::Control u{1.0, 0.2};
    double prev_theta = 0.0;  // initial theta of State::Zero()
    int wrap_events = 0;
    for (int k = 0; k < 1000; ++k) {
        noisy.step(u);
        const double theta = noisy.state()[2];
        EXPECT_GE(theta, -kPi);
        EXPECT_LE(theta, kPi);
        // A wrap shows up as a jump of more than pi between consecutive
        // samples (one step's noise is far smaller). Counting them keeps the
        // test from passing vacuously if the wrap never fires.
        if (std::abs(theta - prev_theta) > kPi) {
            ++wrap_events;
        }
        prev_theta = theta;
    }
    EXPECT_GT(wrap_events, 0);
}

// All-zero sigmas: randomness is not consumed, trajectory stays deterministic.
TEST(NoisySimulatorTest, ZeroSigmasStayDeterministic) {
    const rsse::SimulationConfig sim_cfg;
    rsse::Simulator ref(sim_cfg);
    rsse::RngStreams streams(42);
    rsse::NoisySimulator noisy(sim_cfg, rsse::State::Zero(),
                               std::make_unique<rsse::GaussianProcessNoise>(0.0, 0.0, 0.0),
                               streams);
    const rsse::Control u{1.0, 0.2};
    for (int k = 0; k < 100; ++k) {
        ref.step(u);
        noisy.step(u);
        EXPECT_TRUE(noisy.state().isApprox(ref.state(), kTol));
    }
    // No randomness was consumed: the named streams still match a fresh
    // stream set's first draws.
    std::normal_distribution<double> dist_a(0.0, 1.0);
    std::normal_distribution<double> dist_b(0.0, 1.0);
    rsse::RngStreams fresh(42);
    EXPECT_DOUBLE_EQ(dist_a(streams.stream(rsse::rng_stream_names::process_x)),
                     dist_b(fresh.stream(rsse::rng_stream_names::process_x)));
}

// An injected integrator drives the trajectory: with a null process-noise
// model the result matches a Simulator stepped with the same integrator, and
// (omega != 0, large dt) differs from the default Exact trajectory, proving
// the injection took effect.
TEST(NoisySimulatorTest, InjectedIntegratorDrivesTrajectory) {
    rsse::SimulationConfig cfg;
    cfg.dt = 0.5;
    rsse::RngStreams streams(42);  // unused with null process noise; required by ctor
    rsse::NoisySimulator noisy(cfg, rsse::State::Zero(), nullptr, streams,
                               std::make_unique<rsse::EulerIntegrator>(
                                   std::make_unique<rsse::UnicycleKinematics>()));
    rsse::Simulator euler_ref(cfg, rsse::State::Zero(),
                              std::make_unique<rsse::EulerIntegrator>(
                                  std::make_unique<rsse::UnicycleKinematics>()));
    rsse::Simulator exact_ref(cfg);  // default Exact for the contrast
    const rsse::Control u{1.0, 0.2};
    for (int k = 0; k < 10; ++k) {
        noisy.step(u);
        euler_ref.step(u);
        exact_ref.step(u);
        EXPECT_TRUE(noisy.state().isApprox(euler_ref.state(), kTol));
        EXPECT_FALSE(noisy.state().isApprox(exact_ref.state(), kTol));  // != Exact
    }
}
