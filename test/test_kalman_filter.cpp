#include "robot_simulator_state_estimation/integrator.hpp"
#include "robot_simulator_state_estimation/kalman_filter.hpp"
#include "robot_simulator_state_estimation/type.hpp"

#include <cmath>

#include <gtest/gtest.h>

namespace rsse = robot_simulator_state_estimation;

namespace {

constexpr double kTol = 1e-12;
constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 6.28318530717958647693;

}  // namespace

// Predict-only (no update): the state follows the filter's integrator (default
// Euler) exactly when Q = 0.
TEST(KalmanFilterTest, PredictMatchesEulerIntegrator) {
    const rsse::State x0{0.0, 0.0, 0.0};
    rsse::KalmanFilter filter(x0, Eigen::Matrix3d::Identity(),
                              Eigen::Matrix3d::Zero(), Eigen::Matrix2d::Zero());
    rsse::EulerIntegrator euler(std::make_unique<rsse::UnicycleKinematics>());
    const rsse::Control u{1.0, 0.2};
    rsse::State expected = x0;
    for (int k = 0; k < 50; ++k) {
        filter.predict(u, 0.01);
        expected = euler.step(expected, u, 0.01);
        EXPECT_TRUE(filter.state().isApprox(expected, 1e-12));
    }
}

// The filter uses the Integrator injected via the constructor (here an
// ExactIntegrator instead of the default Euler): with omega != 0 the exact
// arc differs from the Euler approximation, so this guards the injection path.
TEST(KalmanFilterTest, PredictMatchesInjectedExactIntegrator) {
    const rsse::State x0{0.0, 0.0, 0.0};
    rsse::KalmanFilter filter(x0, Eigen::Matrix3d::Identity(),
                              Eigen::Matrix3d::Zero(), Eigen::Matrix2d::Zero(),
                              std::make_unique<rsse::ExactIntegrator>());
    rsse::ExactIntegrator exact;
    const rsse::Control u{1.0, 0.5};  // omega != 0 distinguishes exact from Euler
    rsse::State expected = x0;
    for (int k = 0; k < 50; ++k) {
        filter.predict(u, 0.01);
        expected = exact.step(expected, u, 0.01);
        EXPECT_TRUE(filter.state().isApprox(expected, kTol));
    }
}

// Covariance propagates as P = F P F^T + Q with F the Jacobian at the estimate.
TEST(KalmanFilterTest, CovariancePropagation) {
    const rsse::State x0{0.0, 0.0, 0.5};
    Eigen::Matrix3d P0;
    P0 << 4.0, 1.0, 0.0,
          1.0, 2.0, 0.5,
          0.0, 0.5, 3.0;
    Eigen::Matrix3d q_density = Eigen::Matrix3d::Zero();
    q_density(0, 0) = 0.1;
    q_density(1, 1) = 0.2;
    q_density(2, 2) = 0.3;
    rsse::KalmanFilter filter(x0, P0, q_density, Eigen::Matrix2d::Zero());

    const double dt = 0.1;
    const rsse::Control u{1.0, 0.0};  // v = 1; w does not enter F

    // Jacobian at the pre-prediction estimate (theta = 0.5):
    // F = [1, 0, -v sin(theta) dt; 0, 1, v cos(theta) dt; 0, 0, 1]
    const double s = std::sin(0.5);
    const double c = std::cos(0.5);
    Eigen::Matrix3d F;
    F << 1.0, 0.0, -s * dt,
         0.0, 1.0,  c * dt,
         0.0, 0.0,  1.0;
    // Q = diag(q^2 * dt) from the spectral density.
    Eigen::Matrix3d Q = Eigen::Matrix3d::Zero();
    Q(0, 0) = 0.1 * 0.1 * dt;
    Q(1, 1) = 0.2 * 0.2 * dt;
    Q(2, 2) = 0.3 * 0.3 * dt;
    const Eigen::Matrix3d expected = F * P0 * F.transpose() + Q;

    filter.predict(u, dt);
    EXPECT_TRUE(filter.covariance().isApprox(expected, 1e-12));
}

// Ordering guard: F must be evaluated at the PRE-prediction estimate. With
// omega != 0 the step changes theta, so an F evaluated after the step (at
// theta + omega*dt) would differ well beyond kTol. CovariancePropagation
// uses omega = 0 and cannot detect such a swap.
TEST(KalmanFilterTest, CovarianceUsesPrePredictionJacobian) {
    const rsse::State x0{0.0, 0.0, 0.3};
    const Eigen::Matrix3d P0 = Eigen::Matrix3d::Identity();
    rsse::KalmanFilter filter(x0, P0, Eigen::Matrix3d::Zero(),
                              Eigen::Matrix2d::Zero());
    const double dt = 0.1;
    const rsse::Control u{1.0, 0.5};  // v = 1; omega != 0 so theta moves during the step

    // F = I + J*dt at the PRE-step estimate (theta = 0.3):
    // F = [1, 0, -v sin(theta) dt; 0, 1, v cos(theta) dt; 0, 0, 1]
    Eigen::Matrix3d F = Eigen::Matrix3d::Identity();
    F(0, 2) = -std::sin(0.3) * dt;
    F(1, 2) = std::cos(0.3) * dt;

    filter.predict(u, dt);
    // Q = 0, so P = F P0 F^T exactly.
    EXPECT_TRUE(filter.covariance().isApprox(F * P0 * F.transpose(), kTol));
}

// Regression guard: with control_covariance left at its default (Zero), the
// covariance after predict must be bit-identical to the process-noise-only
// propagation P = F P0 F^T + diag(q^2 * dt) that existed before control
// noise was added.
TEST(KalmanFilterTest, ZeroControlCovarianceLeavesQUnchanged) {
    const rsse::State x0{0.0, 0.0, 0.5};
    Eigen::Matrix3d P0;
    P0 << 4.0, 1.0, 0.0,
          1.0, 2.0, 0.5,
          0.0, 0.5, 3.0;
    Eigen::Matrix3d q_density = Eigen::Matrix3d::Zero();
    q_density(0, 0) = 0.1;
    q_density(1, 1) = 0.2;
    q_density(2, 2) = 0.3;
    rsse::KalmanFilter filter(x0, P0, q_density, Eigen::Matrix2d::Zero());

    const double dt = 0.1;
    const rsse::Control u{1.0, 0.0};

    // F at the pre-prediction estimate (theta = 0.5):
    // F = [1, 0, -v sin(theta) dt; 0, 1, v cos(theta) dt; 0, 0, 1]
    const double s = std::sin(0.5);
    const double c = std::cos(0.5);
    Eigen::Matrix3d F;
    F << 1.0, 0.0, -s * dt,
         0.0, 1.0,  c * dt,
         0.0, 0.0,  1.0;
    // Q = diag(q^2 * dt) from the spectral density.
    Eigen::Matrix3d Q = Eigen::Matrix3d::Zero();
    Q(0, 0) = 0.1 * 0.1 * dt;
    Q(1, 1) = 0.2 * 0.2 * dt;
    Q(2, 2) = 0.3 * 0.3 * dt;
    const Eigen::Matrix3d expected = F * P0 * F.transpose() + Q;

    filter.predict(u, dt);
    // Bit-exact: adding G * 0 * G^T must not perturb a single bit of Q.
    EXPECT_TRUE((filter.covariance().array() == expected.array()).all());
}

// Euler, state (0,0,0), control (0,0): F = I, G = [[dt,0],[0,0],[0,dt]].
// P_after = P0 + diag(dt^2*sigma_v^2, 0, dt^2*sigma_w^2).
TEST(KalmanFilterTest, ControlCovarianceAddsToQ) {
    const double dt = 0.01;
    const double sigma_v = 0.006415, sigma_w = 0.021392;
    Eigen::Matrix2d sigma_u;
    sigma_u << sigma_v * sigma_v, 0.0, 0.0, sigma_w * sigma_w;
    const rsse::State x0 = rsse::State::Zero();
    const Eigen::Matrix3d P0 = Eigen::Matrix3d::Identity();
    rsse::KalmanFilter kf(x0, P0, /*q_density=*/Eigen::Matrix3d::Zero(),
                          /*R=*/Eigen::Matrix2d::Zero(),
                          /*integrator=*/std::make_unique<rsse::EulerIntegrator>(
                              std::make_unique<rsse::UnicycleKinematics>()),
                          sigma_u);
    const rsse::Control u = rsse::Control::Zero();
    kf.predict(u, dt);
    // F = I (state 0, control 0, Euler), G = [[dt,0],[0,0],[0,dt]]
    // Q = G Sigma_u G^T = diag(dt^2 sigma_v^2, 0, dt^2 sigma_w^2)
    Eigen::Matrix3d expected = P0;
    expected(0, 0) += dt * dt * sigma_v * sigma_v;
    expected(2, 2) += dt * dt * sigma_w * sigma_w;
    EXPECT_TRUE((kf.covariance() - expected).isZero(1e-12));
}

// theta != 0: G = [[cos(theta)*dt, 0],[sin(theta)*dt, 0],[0, dt]], so the
// control noise lands on both x and y with a sin/cos split instead of only
// on x. State (0,0,theta), control (0,0): F = I (v = 0 kills the state
// Jacobian), P_after = P0 + G Sigma_u G^T.
TEST(KalmanFilterTest, ControlCovarianceUsesThetaDependentG) {
    const double dt = 0.01;
    const double sigma_v = 0.006415, sigma_w = 0.021392;
    Eigen::Matrix2d sigma_u;
    sigma_u << sigma_v * sigma_v, 0.0, 0.0, sigma_w * sigma_w;
    const double theta = 0.5;
    const rsse::State x0{0.0, 0.0, theta};
    const Eigen::Matrix3d P0 = Eigen::Matrix3d::Identity();
    rsse::KalmanFilter kf(x0, P0, /*q_density=*/Eigen::Matrix3d::Zero(),
                          /*R=*/Eigen::Matrix2d::Zero(),
                          /*integrator=*/std::make_unique<rsse::EulerIntegrator>(
                              std::make_unique<rsse::UnicycleKinematics>()),
                          sigma_u);
    const rsse::Control u = rsse::Control::Zero();
    kf.predict(u, dt);
    // Q = G Sigma_u G^T with G = [[cos(theta)*dt, 0], [sin(theta)*dt, 0],
    //                             [0, dt]]:
    //   Q(0,0) = cos^2(theta) dt^2 sigma_v^2
    //   Q(0,1) = Q(1,0) = sin(theta)cos(theta) dt^2 sigma_v^2
    //   Q(1,1) = sin^2(theta) dt^2 sigma_v^2
    //   Q(2,2) = dt^2 sigma_w^2
    const double c = std::cos(theta);
    const double s = std::sin(theta);
    const double dv = dt * dt * sigma_v * sigma_v;
    Eigen::Matrix3d expected = P0;
    expected(0, 0) += c * c * dv;
    expected(0, 1) += s * c * dv;
    expected(1, 0) += s * c * dv;
    expected(1, 1) += s * s * dv;
    expected(2, 2) += dt * dt * sigma_w * sigma_w;
    EXPECT_TRUE((kf.covariance() - expected).isZero(1e-12));
}

// Update with an exact observation and R = 0 leaves the state unchanged and
// keeps covariance finite.
TEST(KalmanFilterTest, ExactObservationZeroNoise) {
    rsse::KalmanFilter filter(rsse::State{1.0, 2.0, 0.3},
                              Eigen::Matrix3d::Identity(),
                              Eigen::Matrix3d::Zero(), Eigen::Matrix2d::Zero());
    const rsse::Observation z{1.0, 2.0};  // h(x) = (x, y) = (1, 2)
    filter.update(z);
    EXPECT_TRUE(filter.state().isApprox(rsse::State{1.0, 2.0, 0.3}, 1e-9));
    EXPECT_TRUE(filter.covariance().allFinite());
}

// A singular innovation covariance must not produce NaN. With an exactly-known
// initial position on both observed axes (P0 = diag(0, 0, *)) and R = 0, the
// innovation covariance S = H P H^T + R is zero; there is no uncertainty to
// trade, so the update keeps the state unchanged instead of emitting NaN.
TEST(KalmanFilterTest, SingularInnovationCovarianceStaysFinite) {
    Eigen::Matrix3d P0 = Eigen::Matrix3d::Zero();
    P0(2, 2) = 1.0;  // theta variance only; observed axes exactly known
    rsse::KalmanFilter filter(rsse::State{1.0, 2.0, 0.3}, P0,
                              Eigen::Matrix3d::Zero(), Eigen::Matrix2d::Zero());
    const rsse::Observation z{5.0, -3.0};  // disagrees with the state
    filter.update(z);
    EXPECT_TRUE(filter.state().allFinite());
    EXPECT_TRUE(filter.state().isApprox(rsse::State{1.0, 2.0, 0.3}, kTol));
    EXPECT_TRUE(filter.covariance().allFinite());
}

// Update reduces covariance and moves the state toward the observation.
TEST(KalmanFilterTest, UpdateCorrectsTowardObservation) {
    Eigen::Matrix2d R;
    R << 0.25, 0.0, 0.0, 0.25;
    rsse::KalmanFilter filter(rsse::State{0.0, 0.0, 0.0},
                              Eigen::Matrix3d::Identity(),
                              Eigen::Matrix3d::Zero(), R);
    const rsse::Observation z{1.0, 0.0};
    filter.update(z);
    // S = H P H^T + R = 1.25 I, K = P H^T S^-1 = diag(0.8, 0.8, 0) on the
    // observed axes, so x += K nu = (0.8, 0, 0) and P = (I - KH) P =
    // diag(0.2, 0.2, 1): the observed axes shrink, theta is untouched.
    EXPECT_TRUE(filter.state().isApprox(rsse::State{0.8, 0.0, 0.0}, kTol));
    Eigen::Matrix3d expected_P = Eigen::Matrix3d::Zero();
    expected_P(0, 0) = 0.2;
    expected_P(1, 1) = 0.2;
    expected_P(2, 2) = 1.0;
    EXPECT_TRUE(filter.covariance().isApprox(expected_P, kTol));
}

// Theta is wrapped into [-pi, pi] after update.
TEST(KalmanFilterTest, ThetaWrappedAfterUpdate) {
    // An x-theta cross-covariance moves theta during the update: starting at
    // theta = 3.0 (just below pi), the update adds 0.25 and the result wraps.
    Eigen::Matrix3d P0;
    P0 << 1.0, 0.0, 0.5,
          0.0, 1.0, 0.0,
          0.5, 0.0, 1.0;
    const Eigen::Matrix2d R = Eigen::Matrix2d::Identity();
    rsse::KalmanFilter filter(rsse::State{0.0, 0.0, 3.0}, P0,
                              Eigen::Matrix3d::Zero(), R);
    const rsse::Observation z{1.0, 0.0};
    filter.update(z);
    // S = 2 I, K = P H^T / 2: K nu = (0.5, 0, 0.25), so theta = 3.25 > pi
    // and wraps to 3.25 - 2 pi.
    EXPECT_TRUE(filter.state().isApprox(rsse::State{0.5, 0.0, 3.25 - kTwoPi}, kTol));
    EXPECT_GE(filter.state()[2], -kPi);
    EXPECT_LE(filter.state()[2], kPi);
}

// A consistent model with exact observations tracks the truth (straight line
// v=1, w=0: truth x grows linearly, estimate converges).
TEST(KalmanFilterTest, TracksConsistentTruth) {
    rsse::EulerIntegrator euler(std::make_unique<rsse::UnicycleKinematics>());
    const rsse::Control u{1.0, 0.0};  // straight line
    rsse::State truth = rsse::State{0.0, 0.0, 0.0};

    const Eigen::Matrix3d P0 = Eigen::Matrix3d::Identity() * 100.0;  // large
    const Eigen::Matrix2d R = Eigen::Matrix2d::Identity() * 1e-8;    // near-exact
    rsse::KalmanFilter filter(truth, P0, Eigen::Matrix3d::Zero(), R);

    const double dt = 0.01;
    for (int k = 0; k < 500; ++k) {
        filter.predict(u, dt);
        truth = euler.step(truth, u, dt);
        const rsse::Observation z{truth[0], truth[1]};  // exact position
        filter.update(z);
    }
    EXPECT_NEAR(filter.state()[0], truth[0], 1e-3);
    EXPECT_NEAR(filter.state()[1], truth[1], 1e-3);
}

// --- linearized configuration (Euler over the fixed theta = 0 linearization) ---

// Predict-only (Q = 0, no update): a straight line (v=1, w=0, theta=0) gives
// x growing by v*dt per step, y and theta unchanged.
TEST(KalmanFilterTest, PredictStraightLineLinearized) {
    rsse::KalmanFilter filter(rsse::State::Zero(), Eigen::Matrix3d::Identity(),
                              Eigen::Matrix3d::Zero(), Eigen::Matrix2d::Zero(),
                              std::make_unique<rsse::EulerIntegrator>(
                                  std::make_unique<rsse::LinearizedUnicycleKinematics>()));
    const rsse::Control u{1.0, 0.0};
    for (int k = 1; k <= 10; ++k) {
        filter.predict(u, 0.01);
        EXPECT_DOUBLE_EQ(filter.state()[0], 0.01 * k);
        EXPECT_DOUBLE_EQ(filter.state()[1], 0.0);
        EXPECT_DOUBLE_EQ(filter.state()[2], 0.0);
    }
}

// Covariance propagates as P = F_lin P F_lin^T + Q with the fixed theta=0
// linearization: F_lin does not depend on the current estimate.
TEST(KalmanFilterTest, CovariancePropagationLinearized) {
    const rsse::State x0{0.0, 0.0, 0.5};
    Eigen::Matrix3d P0;
    P0 << 4.0, 1.0, 0.0,
          1.0, 2.0, 0.5,
          0.0, 0.5, 3.0;
    Eigen::Matrix3d q_density = Eigen::Matrix3d::Zero();
    q_density(0, 0) = 0.1;
    q_density(1, 1) = 0.2;
    q_density(2, 2) = 0.3;
    rsse::KalmanFilter filter(x0, P0, q_density, Eigen::Matrix2d::Zero(),
                              std::make_unique<rsse::EulerIntegrator>(
                                  std::make_unique<rsse::LinearizedUnicycleKinematics>()));

    const double dt = 0.1;
    const rsse::Control u{1.0, 0.0};  // v = 1; w does not enter F_lin

    // Fixed linearization at theta = 0 (independent of x0[2] = 0.5):
    // F_lin = [1, 0, 0; 0, 1, v dt; 0, 0, 1].
    Eigen::Matrix3d F_lin;
    F_lin << 1.0, 0.0, 0.0,
             0.0, 1.0, 1.0 * dt,
             0.0, 0.0, 1.0;
    // Q = diag(q^2 * dt) from the spectral density.
    Eigen::Matrix3d Q = Eigen::Matrix3d::Zero();
    Q(0, 0) = 0.1 * 0.1 * dt;
    Q(1, 1) = 0.2 * 0.2 * dt;
    Q(2, 2) = 0.3 * 0.3 * dt;

    filter.predict(u, dt);
    // Mean: one Euler step on the linearized model from x0 gives
    // (v dt, v dt theta0, theta0) = (0.1, 0.05, 0.5).
    EXPECT_TRUE(filter.state().isApprox(rsse::State{0.1, 0.05, 0.5}, kTol));
    const Eigen::Matrix3d expected = F_lin * P0 * F_lin.transpose() + Q;
    EXPECT_TRUE(filter.covariance().isApprox(expected, kTol));
}

// Theta stays wrapped into [-pi, pi] even after many turning steps: the linear
// model adds w*dt to theta without bound, so predict must wrap it.
TEST(KalmanFilterTest, ThetaStaysWrappedLinearized) {
    rsse::KalmanFilter filter(rsse::State::Zero(), Eigen::Matrix3d::Identity(),
                              Eigen::Matrix3d::Zero(), Eigen::Matrix2d::Zero(),
                              std::make_unique<rsse::EulerIntegrator>(
                                  std::make_unique<rsse::LinearizedUnicycleKinematics>()));
    // w = 0.2 rad/s sweeps 4 rad over 2000 steps, so the run crosses the
    // +pi wrap boundary once (unwrapped theta would reach 4 rad).
    const rsse::Control u{1.0, 0.2};
    const double dt = 0.01;
    double previous_theta = 0.0;
    bool wrapped = false;
    for (int k = 1; k <= 2000; ++k) {
        filter.predict(u, dt);
        const double theta = filter.state()[2];
        EXPECT_GE(theta, -kPi);
        EXPECT_LE(theta, kPi);
        if (theta < previous_theta) {
            wrapped = true;  // crossed +pi and came back at -pi
        }
        previous_theta = theta;
    }
    EXPECT_TRUE(wrapped);  // the run actually crossed the wrap boundary
}

// The fixed linear model diverges from the true nonlinear motion as theta
// grows, yet the covariance stays finite.
TEST(KalmanFilterTest, DivergesFromNonlinearButStaysFinite) {
    rsse::ExactIntegrator exact;
    const rsse::Control u{1.0, 0.2};  // turning: theta reaches ~2 rad in 10 s
    rsse::State truth = rsse::State::Zero();
    rsse::KalmanFilter filter(rsse::State::Zero(), Eigen::Matrix3d::Identity(),
                              Eigen::Matrix3d::Zero(), Eigen::Matrix2d::Zero(),
                              std::make_unique<rsse::EulerIntegrator>(
                                  std::make_unique<rsse::LinearizedUnicycleKinematics>()));
    const double dt = 0.01;
    double gap_when_theta_large = 0.0;
    bool captured = false;
    for (int k = 1; k <= 1000; ++k) {
        filter.predict(u, dt);
        truth = exact.step(truth, u, dt);
        if (!captured && truth[2] > 0.5) {
            gap_when_theta_large = (filter.state() - truth).norm();
            captured = true;
        }
    }
    const double final_gap = (filter.state() - truth).norm();
    EXPECT_TRUE(captured);
    EXPECT_GT(final_gap, gap_when_theta_large);  // divergence keeps growing
    EXPECT_GT(final_gap, 1.0);                   // clearly separated by t = 10 s
    EXPECT_TRUE(filter.covariance().allFinite());
}