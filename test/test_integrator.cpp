#include "robot_simulator_state_estimation/integrator.hpp"
#include "robot_simulator_state_estimation/kinematics.hpp"
#include "robot_simulator_state_estimation/type.hpp"
#include <cmath>
#include <memory>
#include <stdexcept>
#include <gtest/gtest.h>
namespace rsse = robot_simulator_state_estimation;
namespace { constexpr double kPi = 3.14159265358979323846; }

// Euler step: x + f(x,u)*dt. At theta=0, f=(v,0,w).
TEST(EulerIntegratorTest, StepIsExplicitEuler) {
    rsse::EulerIntegrator e(std::make_unique<rsse::UnicycleKinematics>());
    const rsse::State expected{1.1, 2.0, 0.05};  // {1,2,0} + {1,0,0.5}*0.1
    EXPECT_TRUE(e.step(rsse::State{1.0, 2.0, 0.0}, rsse::Control{1.0, 0.5}, 0.1).isApprox(expected, 1e-12));
}

// Euler jacobian: F = I + (df/dx)*dt. At theta=0, v=1: F(1,2)=v*dt.
TEST(EulerIntegratorTest, JacobianIsIdentityPlusJtimesDt) {
    rsse::EulerIntegrator e(std::make_unique<rsse::UnicycleKinematics>());
    Eigen::Matrix3d expected = Eigen::Matrix3d::Identity();
    expected(1, 2) = 0.1;  // v*cos(0)*dt = 1*0.1
    EXPECT_TRUE(e.jacobian(rsse::State{0.0, 0.0, 0.0}, rsse::Control{1.0, 0.5}, 0.1).isApprox(expected, 1e-12));
}

// Exact with omega=0 must equal pure translation (s=1), matching Euler exactly.
TEST(ExactIntegratorTest, MatchesEulerForZeroOmega) {
    rsse::ExactIntegrator exact;
    rsse::EulerIntegrator euler(std::make_unique<rsse::UnicycleKinematics>());
    const rsse::State s{1.0, -2.0, 0.7};
    const rsse::Control u{1.5, 0.0};  // omega = 0
    EXPECT_TRUE(exact.step(s, u, 0.3).isApprox(euler.step(s, u, 0.3), 1e-12));
}

// Exact arc, hand-computed: v=1, omega=pi, dt=1 (half circle, radius 1/pi).
// s = sinc(pi/2) = 2/pi; start (0,0,0) -> (0, 2/pi, pi).
TEST(ExactIntegratorTest, HalfCircleArc) {
    rsse::ExactIntegrator exact;
    const rsse::State expected{0.0, 2.0 / kPi, kPi};
    EXPECT_TRUE(exact.step(rsse::State{0.0, 0.0, 0.0}, rsse::Control{1.0, kPi}, 1.0).isApprox(expected, 1e-12));
}

// Exact jacobian on the half-circle case: F(0,2) = -v dt sin(theta+w dt/2) s = -2/pi.
TEST(ExactIntegratorTest, JacobianHalfCircle) {
    rsse::ExactIntegrator exact;
    Eigen::Matrix3d expected = Eigen::Matrix3d::Identity();
    expected(0, 2) = -2.0 / kPi;  // -1*1*sin(pi/2)*(2/pi)
    EXPECT_TRUE(exact.jacobian(rsse::State{0.0, 0.0, 0.0}, rsse::Control{1.0, kPi}, 1.0).isApprox(expected, 1e-12));
}

// omega exactly 0 must not produce NaN (the sinc 0/0 branch).
TEST(ExactIntegratorTest, ZeroOmegaNoNaN) {
    rsse::ExactIntegrator exact;
    const rsse::State next = exact.step(rsse::State{0.0, 0.0, 0.0}, rsse::Control{1.0, 0.0}, 0.5);
    EXPECT_TRUE(next.allFinite());
    EXPECT_TRUE(exact.jacobian(rsse::State{0.0, 0.0, 0.0}, rsse::Control{1.0, 0.0}, 0.5).allFinite());
}

// Tiny omega: no NaN and agrees with the zero-omega (straight) result.
TEST(ExactIntegratorTest, TinyOmegaStaysFiniteAndMatchesStraight) {
    rsse::ExactIntegrator exact;
    const rsse::State s{0.0, 0.0, 0.0};
    const rsse::State tiny = exact.step(s, rsse::Control{1.0, 1e-12}, 0.01);
    const rsse::State straight = exact.step(s, rsse::Control{1.0, 0.0}, 0.01);
    EXPECT_TRUE(tiny.allFinite());
    EXPECT_TRUE(tiny.isApprox(straight, 1e-9));
}

// RK4 with omega=0 reduces to Euler (= Exact): all stages share theta.
TEST(RK4IntegratorTest, MatchesEulerForZeroOmega) {
    rsse::RK4Integrator rk4(std::make_unique<rsse::UnicycleKinematics>());
    rsse::EulerIntegrator euler(std::make_unique<rsse::UnicycleKinematics>());
    const rsse::State s{1.0, -2.0, 0.7};
    const rsse::Control u{1.5, 0.0};
    EXPECT_TRUE(rk4.step(s, u, 0.3).isApprox(euler.step(s, u, 0.3), 1e-12));
}

// RK4 is closer to the exact solution than Euler for a turning control.
TEST(RK4IntegratorTest, MoreAccurateThanEuler) {
    rsse::RK4Integrator rk4(std::make_unique<rsse::UnicycleKinematics>());
    rsse::EulerIntegrator euler(std::make_unique<rsse::UnicycleKinematics>());
    rsse::ExactIntegrator exact;
    const rsse::State s{0.0, 0.0, 0.0};
    const rsse::Control u{1.0, 0.5};
    const double dt = 0.1;
    const double rk4_err = (rk4.step(s, u, dt) - exact.step(s, u, dt)).norm();
    const double euler_err = (euler.step(s, u, dt) - exact.step(s, u, dt)).norm();
    EXPECT_LT(rk4_err, euler_err);
}

// Analytic RK4 jacobian matches the central-difference jacobian of step.
// (Finite differences are used ONLY here, to validate the analytic form.)
TEST(RK4IntegratorTest, JacobianMatchesFiniteDifference) {
    rsse::RK4Integrator rk4(std::make_unique<rsse::UnicycleKinematics>());
    const rsse::State s{0.3, -0.7, 0.9};
    const rsse::Control u{1.2, 0.4};
    const double dt = 0.05;
    const Eigen::Matrix3d analytic = rk4.jacobian(s, u, dt);

    const double h = 1e-6;
    Eigen::Matrix3d numeric = Eigen::Matrix3d::Zero();
    for (int j = 0; j < 3; ++j) {
        rsse::State sp = s, sm = s;
        sp[j] += h; sm[j] -= h;
        numeric.col(j) = (rk4.step(sp, u, dt) - rk4.step(sm, u, dt)) / (2.0 * h);
    }
    EXPECT_TRUE(analytic.isApprox(numeric, 1e-5));
}

// --- control Jacobian numeric validation ---

// Control Jacobian matches central differences of step() w.r.t. control.
void expect_control_jacobian_matches_numeric(
        const rsse::Integrator& integrator, const rsse::State& x,
        const rsse::Control& u, double dt) {
    const Eigen::Matrix<double,3,2> G = integrator.control_jacobian(x, u, dt);
    const double eps = 1e-6;
    for (int i = 0; i < 2; ++i) {
        rsse::Control up = u, um = u;
        up[i] += eps; um[i] -= eps;
        const rsse::State sp = integrator.step(x, up, dt);
        const rsse::State sm = integrator.step(x, um, dt);
        const Eigen::Vector3d numeric = (sp - sm) / (2.0 * eps);
        for (int r = 0; r < 3; ++r) {
            EXPECT_NEAR(G(r, i), numeric[r], 1e-7)
                << "integrator row " << r << " col " << i;
        }
    }
}

TEST(IntegratorTest, EulerControlJacobianNumeric) {
    rsse::EulerIntegrator e(std::make_unique<rsse::UnicycleKinematics>());
    rsse::State x; x << 1.0, -2.0, 0.5;
    rsse::Control u; u << -1.0, 0.4;  // v < 0, omega != 0
    expect_control_jacobian_matches_numeric(e, x, u, 0.01);
}

TEST(IntegratorTest, Rk4ControlJacobianNumeric) {
    rsse::RK4Integrator r(std::make_unique<rsse::UnicycleKinematics>());
    rsse::State x; x << 0.0, 0.0, 0.9;
    rsse::Control u; u << 2.0, -0.3;
    expect_control_jacobian_matches_numeric(r, x, u, 0.01);
}

TEST(IntegratorTest, ExactControlJacobianNumeric) {
    rsse::ExactIntegrator ex;  // exact discards kinematics
    rsse::State x; x << 0.0, 0.0, 0.3;
    rsse::Control u; u << 1.0, 0.5;
    expect_control_jacobian_matches_numeric(ex, x, u, 0.01);
}

// --- create_integrator ---

// Each name builds the matching integrator; with omega != 0 the schemes
// differ, so each is pinned by a step match over several steps.
TEST(CreateIntegratorTest, BuildsIntegratorByName) {
    const rsse::State x0{0.0, 0.0, 0.5};
    const rsse::Control u{1.0, 0.5};
    const double dt = 0.01;

    {  // "euler" wraps the given kinematics
        auto integrator = rsse::create_integrator(
            "euler", std::make_unique<rsse::UnicycleKinematics>());
        rsse::EulerIntegrator expected(std::make_unique<rsse::UnicycleKinematics>());
        rsse::State state = x0;
        rsse::State expected_state = x0;
        for (int k = 0; k < 10; ++k) {
            state = integrator->step(state, u, dt);
            expected_state = expected.step(expected_state, u, dt);
            EXPECT_TRUE(state.isApprox(expected_state, 1e-12));
        }
    }
    {  // "rk4" wraps the given kinematics
        auto integrator = rsse::create_integrator(
            "rk4", std::make_unique<rsse::UnicycleKinematics>());
        rsse::RK4Integrator expected(std::make_unique<rsse::UnicycleKinematics>());
        rsse::State state = x0;
        rsse::State expected_state = x0;
        for (int k = 0; k < 10; ++k) {
            state = integrator->step(state, u, dt);
            expected_state = expected.step(expected_state, u, dt);
            EXPECT_TRUE(state.isApprox(expected_state, 1e-12));
        }
    }
    {  // "exact" ignores the kinematics argument (unicycle-only closed form)
        auto integrator = rsse::create_integrator(
            "exact", std::make_unique<rsse::UnicycleKinematics>());
        rsse::ExactIntegrator expected;
        rsse::State state = x0;
        rsse::State expected_state = x0;
        for (int k = 0; k < 10; ++k) {
            state = integrator->step(state, u, dt);
            expected_state = expected.step(expected_state, u, dt);
            EXPECT_TRUE(state.isApprox(expected_state, 1e-12));
        }
    }
}

// An unknown name throws std::invalid_argument.
TEST(CreateIntegratorTest, UnknownNameThrows) {
    EXPECT_THROW(rsse::create_integrator(
                     "midpoint", std::make_unique<rsse::UnicycleKinematics>()),
                 std::invalid_argument);
}
