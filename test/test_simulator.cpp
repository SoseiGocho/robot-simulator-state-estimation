#include "robot_simulator_state_estimation/integrator.hpp"
#include "robot_simulator_state_estimation/simulator.hpp"
#include "robot_simulator_state_estimation/type.hpp"

#include <cmath>

#include <gtest/gtest.h>

namespace rsse = robot_simulator_state_estimation;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTol = 1e-12;

rsse::SimulationConfig make_config(double dt) {
    rsse::SimulationConfig config;
    config.dt = dt;
    return config;
}

}  // namespace

// Pure translation: the robot moves v*dt along its heading; theta is unchanged.
TEST(SimulatorTest, PureTranslationMovesAlongHeading) {
    rsse::Simulator simulator(make_config(1.0), rsse::State{0.0, 0.0, kPi / 2});

    simulator.step(rsse::Control{1.0, 0.0});

    const rsse::State expected{0.0, 1.0, kPi / 2};
    EXPECT_TRUE(simulator.state().isApprox(expected, kTol));
}

// Pure rotation: position is unchanged; theta advances by w*dt.
TEST(SimulatorTest, PureRotationKeepsPositionAndAdvancesTheta) {
    rsse::Simulator simulator(make_config(1.0), rsse::State{1.0, 2.0, 0.5});

    simulator.step(rsse::Control{0.0, 1.0});

    const rsse::State expected{1.0, 2.0, 1.5};
    EXPECT_TRUE(simulator.state().isApprox(expected, kTol));
}

// Zero control is the identity map.
TEST(SimulatorTest, ZeroControlKeepsStateUnchanged) {
    const rsse::State initial{1.0, -2.0, -0.7};
    rsse::Simulator simulator(make_config(1.0), initial);

    simulator.step(rsse::Control{0.0, 0.0});

    EXPECT_TRUE(simulator.state().isApprox(initial, kTol));
}

// Negative velocity moves backward along the heading.
TEST(SimulatorTest, NegativeVelocityMovesBackwardAlongHeading) {
    rsse::Simulator simulator(make_config(1.0), rsse::State{0.0, 0.0, 0.0});

    simulator.step(rsse::Control{-1.0, 0.0});

    const rsse::State expected{-1.0, 0.0, 0.0};
    EXPECT_TRUE(simulator.state().isApprox(expected, kTol));
}

// Negative angular velocity decreases theta.
TEST(SimulatorTest, NegativeAngularVelocityDecreasesTheta) {
    rsse::Simulator simulator(make_config(1.0), rsse::State{0.0, 0.0, 0.5});

    simulator.step(rsse::Control{0.0, -1.0});

    const rsse::State expected{0.0, 0.0, -0.5};
    EXPECT_TRUE(simulator.state().isApprox(expected, kTol));
}

// Two half steps of pure translation equal one full step (dt linearity).
TEST(SimulatorTest, HalfStepsMatchFullStepForPureTranslation) {
    const rsse::Control control{1.0, 0.0};
    const rsse::State initial{0.0, 0.0, kPi / 4};

    rsse::Simulator split(make_config(0.5), initial);
    split.step(control);
    split.step(control);

    rsse::Simulator full(make_config(1.0), initial);
    full.step(control);

    EXPECT_TRUE(split.state().isApprox(full.state(), kTol));
}

// Two half steps of pure rotation equal one full step (dt linearity).
TEST(SimulatorTest, HalfStepsMatchFullStepForPureRotation) {
    const rsse::Control control{0.0, 1.0};
    const rsse::State initial{1.0, 2.0, 0.5};

    rsse::Simulator split(make_config(0.5), initial);
    split.step(control);
    split.step(control);

    rsse::Simulator full(make_config(1.0), initial);
    full.step(control);

    EXPECT_TRUE(split.state().isApprox(full.state(), kTol));
}

// The initial state is returned before any step is taken.
TEST(SimulatorTest, InitialStateIsReturnedBeforeStepping) {
    const rsse::State initial{1.0, -2.0, 0.5};
    rsse::Simulator simulator(make_config(1.0), initial);

    EXPECT_TRUE(simulator.state().isApprox(initial, kTol));
}

// Theta is wrapped into [-pi, pi] after integration.
TEST(SimulatorTest, ThetaWrapsIntoMinusPiPiRange) {
    rsse::Simulator simulator(make_config(1.0), rsse::State{0.0, 0.0, kPi - 0.5});

    simulator.step(rsse::Control{0.0, 1.0});

    // (pi - 0.5) + 1 = pi + 0.5 wraps to 0.5 - pi.
    const rsse::State expected{0.0, 0.0, 0.5 - kPi};
    EXPECT_TRUE(simulator.state().isApprox(expected, kTol));
}

// A full turn (2*pi) returns theta to its original value.
TEST(SimulatorTest, FullTurnReturnsThetaToOriginalValue) {
    rsse::Simulator simulator(make_config(1.0), rsse::State{0.0, 0.0, 0.3});

    simulator.step(rsse::Control{0.0, 2.0 * kPi});

    const rsse::State expected{0.0, 0.0, 0.3};
    EXPECT_TRUE(simulator.state().isApprox(expected, kTol));
}

// set_state overwrites the internal state; a subsequent step starts from it.
TEST(SimulatorTest, SetStateChangesTrajectory) {
    rsse::SimulationConfig cfg;  // dt=0.01
    rsse::Simulator sim(cfg);
    const rsse::State target{5.0, -3.0, 1.0};
    sim.set_state(target);
    EXPECT_TRUE(sim.state().isApprox(target, 1e-12));
    // After one step the state follows the Simulator's integrator (default exact).
    sim.step(rsse::Control{1.0, 0.0});
    rsse::ExactIntegrator integrator;
    EXPECT_TRUE(sim.state().isApprox(integrator.step(target, rsse::Control{1.0, 0.0}, cfg.dt), 1e-12));
}

// The default Simulator integrates with ExactIntegrator: a turning control
// (omega != 0) distinguishes the exact arc from the Euler approximation.
TEST(SimulatorTest, StepFollowsDefaultExactIntegrator) {
    rsse::SimulationConfig cfg;  // dt=0.01
    const rsse::State initial{0.0, 0.0, 0.5};  // theta stays in [-pi, pi] after the step
    const rsse::Control control{1.0, 0.5};
    rsse::Simulator simulator(cfg, initial);

    simulator.step(control);

    rsse::ExactIntegrator integrator;
    EXPECT_TRUE(simulator.state().isApprox(integrator.step(initial, control, cfg.dt), 1e-12));
}

// The Simulator uses the Integrator injected via the constructor (here an
// EulerIntegrator instead of the default exact): with omega != 0 the Euler
// approximation differs from the exact arc, so this guards the injection path.
TEST(SimulatorTest, StepFollowsInjectedEulerIntegrator) {
    rsse::SimulationConfig cfg;  // dt=0.01
    const rsse::State initial{0.0, 0.0, 0.5};  // theta stays in [-pi, pi] after the step
    const rsse::Control control{1.0, 0.5};
    rsse::Simulator simulator(cfg, initial,
                              std::make_unique<rsse::EulerIntegrator>(
                                  std::make_unique<rsse::UnicycleKinematics>()));

    simulator.step(control);

    rsse::EulerIntegrator integrator(std::make_unique<rsse::UnicycleKinematics>());
    EXPECT_TRUE(simulator.state().isApprox(integrator.step(initial, control, cfg.dt), kTol));
}
