#include "robot_simulator_state_estimation/extended_kalman_filter.hpp"
#include "robot_simulator_state_estimation/integrator.hpp"
#include "robot_simulator_state_estimation/type.hpp"

#include <cmath>

#include <gtest/gtest.h>

namespace rsse = robot_simulator_state_estimation;

namespace {

constexpr double kTol = 1e-12;
constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 6.28318530717958647693;

}  // namespace

// Predict-only (no update): the state follows the EKF's integrator (default
// Euler) exactly when Q = 0.
TEST(ExtendedKalmanFilterTest, PredictMatchesEulerIntegrator) {
    const rsse::State x0{0.0, 0.0, 0.0};
    rsse::ExtendedKalmanFilter ekf(x0, Eigen::Matrix3d::Identity(),
                                   Eigen::Matrix3d::Zero(), Eigen::Matrix2d::Zero());
    rsse::EulerIntegrator euler(std::make_unique<rsse::UnicycleKinematics>());
    const rsse::Control u{1.0, 0.2};
    rsse::State expected = x0;
    for (int k = 0; k < 50; ++k) {
        ekf.predict(u, 0.01);
        expected = euler.step(expected, u, 0.01);
        EXPECT_TRUE(ekf.state().isApprox(expected, 1e-12));
    }
}

// The EKF uses the Integrator injected via the constructor (here an
// ExactIntegrator instead of the default Euler): with omega != 0 the exact
// arc differs from the Euler approximation, so this guards the injection path.
TEST(ExtendedKalmanFilterTest, PredictMatchesInjectedExactIntegrator) {
    const rsse::State x0{0.0, 0.0, 0.0};
    rsse::ExtendedKalmanFilter ekf(x0, Eigen::Matrix3d::Identity(),
                                   Eigen::Matrix3d::Zero(), Eigen::Matrix2d::Zero(),
                                   std::make_unique<rsse::ExactIntegrator>());
    rsse::ExactIntegrator exact;
    const rsse::Control u{1.0, 0.5};  // omega != 0 distinguishes exact from Euler
    rsse::State expected = x0;
    for (int k = 0; k < 50; ++k) {
        ekf.predict(u, 0.01);
        expected = exact.step(expected, u, 0.01);
        EXPECT_TRUE(ekf.state().isApprox(expected, kTol));
    }
}

// Covariance propagates as P = F P F^T + Q with F the Jacobian at the estimate.
TEST(ExtendedKalmanFilterTest, CovariancePropagation) {
    const rsse::State x0{0.0, 0.0, 0.5};
    Eigen::Matrix3d P0;
    P0 << 4.0, 1.0, 0.0,
          1.0, 2.0, 0.5,
          0.0, 0.5, 3.0;
    Eigen::Matrix3d q_density = Eigen::Matrix3d::Zero();
    q_density(0, 0) = 0.1;
    q_density(1, 1) = 0.2;
    q_density(2, 2) = 0.3;
    rsse::ExtendedKalmanFilter ekf(x0, P0, q_density, Eigen::Matrix2d::Zero());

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

    ekf.predict(u, dt);
    EXPECT_TRUE(ekf.covariance().isApprox(expected, 1e-12));
}

// Ordering guard: F must be evaluated at the PRE-prediction estimate. With
// omega != 0 the step changes theta, so an F evaluated after the step (at
// theta + omega*dt) would differ well beyond kTol. CovariancePropagation
// uses omega = 0 and cannot detect such a swap.
TEST(ExtendedKalmanFilterTest, CovarianceUsesPrePredictionJacobian) {
    const rsse::State x0{0.0, 0.0, 0.3};
    const Eigen::Matrix3d P0 = Eigen::Matrix3d::Identity();
    rsse::ExtendedKalmanFilter ekf(x0, P0, Eigen::Matrix3d::Zero(),
                                   Eigen::Matrix2d::Zero());
    const double dt = 0.1;
    const rsse::Control u{1.0, 0.5};  // v = 1; omega != 0 so theta moves during the step

    // F = I + J*dt at the PRE-step estimate (theta = 0.3):
    // F = [1, 0, -v sin(theta) dt; 0, 1, v cos(theta) dt; 0, 0, 1]
    Eigen::Matrix3d F = Eigen::Matrix3d::Identity();
    F(0, 2) = -std::sin(0.3) * dt;
    F(1, 2) = std::cos(0.3) * dt;

    ekf.predict(u, dt);
    // Q = 0, so P = F P0 F^T exactly.
    EXPECT_TRUE(ekf.covariance().isApprox(F * P0 * F.transpose(), kTol));
}

// Update with an exact observation and R = 0 leaves the state unchanged and
// keeps covariance finite.
TEST(ExtendedKalmanFilterTest, ExactObservationZeroNoise) {
    rsse::ExtendedKalmanFilter ekf(rsse::State{1.0, 2.0, 0.3},
                                   Eigen::Matrix3d::Identity(),
                                   Eigen::Matrix3d::Zero(), Eigen::Matrix2d::Zero());
    const rsse::Observation z{1.0, 2.0};  // h(x) = (x, y) = (1, 2)
    ekf.update(z);
    EXPECT_TRUE(ekf.state().isApprox(rsse::State{1.0, 2.0, 0.3}, 1e-9));
    EXPECT_TRUE(ekf.covariance().allFinite());
}

// A singular innovation covariance must not produce NaN. With an exactly-known
// initial position on both observed axes (P0 = diag(0, 0, *)) and R = 0, the
// innovation covariance S = H P H^T + R is zero; there is no uncertainty to
// trade, so the update keeps the state unchanged instead of emitting NaN.
TEST(ExtendedKalmanFilterTest, SingularInnovationCovarianceStaysFinite) {
    Eigen::Matrix3d P0 = Eigen::Matrix3d::Zero();
    P0(2, 2) = 1.0;  // theta variance only; observed axes exactly known
    rsse::ExtendedKalmanFilter ekf(rsse::State{1.0, 2.0, 0.3}, P0,
                                   Eigen::Matrix3d::Zero(), Eigen::Matrix2d::Zero());
    const rsse::Observation z{5.0, -3.0};  // disagrees with the state
    ekf.update(z);
    EXPECT_TRUE(ekf.state().allFinite());
    EXPECT_TRUE(ekf.state().isApprox(rsse::State{1.0, 2.0, 0.3}, kTol));
    EXPECT_TRUE(ekf.covariance().allFinite());
}

// Update reduces covariance and moves the state toward the observation.
TEST(ExtendedKalmanFilterTest, UpdateCorrectsTowardObservation) {
    Eigen::Matrix2d R;
    R << 0.25, 0.0, 0.0, 0.25;
    rsse::ExtendedKalmanFilter ekf(rsse::State{0.0, 0.0, 0.0},
                                   Eigen::Matrix3d::Identity(),
                                   Eigen::Matrix3d::Zero(), R);
    const rsse::Observation z{1.0, 0.0};
    ekf.update(z);
    // S = H P H^T + R = 1.25 I, K = P H^T S^-1 = diag(0.8, 0.8, 0) on the
    // observed axes, so x += K nu = (0.8, 0, 0) and P = (I - KH) P =
    // diag(0.2, 0.2, 1): the observed axes shrink, theta is untouched.
    EXPECT_TRUE(ekf.state().isApprox(rsse::State{0.8, 0.0, 0.0}, kTol));
    Eigen::Matrix3d expected_P = Eigen::Matrix3d::Zero();
    expected_P(0, 0) = 0.2;
    expected_P(1, 1) = 0.2;
    expected_P(2, 2) = 1.0;
    EXPECT_TRUE(ekf.covariance().isApprox(expected_P, kTol));
}

// Theta is wrapped into [-pi, pi] after update.
TEST(ExtendedKalmanFilterTest, ThetaWrappedAfterUpdate) {
    // An x-theta cross-covariance moves theta during the update: starting at
    // theta = 3.0 (just below pi), the update adds 0.25 and the result wraps.
    Eigen::Matrix3d P0;
    P0 << 1.0, 0.0, 0.5,
          0.0, 1.0, 0.0,
          0.5, 0.0, 1.0;
    const Eigen::Matrix2d R = Eigen::Matrix2d::Identity();
    rsse::ExtendedKalmanFilter ekf(rsse::State{0.0, 0.0, 3.0}, P0,
                                   Eigen::Matrix3d::Zero(), R);
    const rsse::Observation z{1.0, 0.0};
    ekf.update(z);
    // S = 2 I, K = P H^T / 2: K nu = (0.5, 0, 0.25), so theta = 3.25 > pi
    // and wraps to 3.25 - 2 pi.
    EXPECT_TRUE(ekf.state().isApprox(rsse::State{0.5, 0.0, 3.25 - kTwoPi}, kTol));
    EXPECT_GE(ekf.state()[2], -kPi);
    EXPECT_LE(ekf.state()[2], kPi);
}

// A consistent model with exact observations tracks the truth (straight line
// v=1, w=0: truth x grows linearly, estimate converges).
TEST(ExtendedKalmanFilterTest, TracksConsistentTruth) {
    rsse::EulerIntegrator euler(std::make_unique<rsse::UnicycleKinematics>());
    const rsse::Control u{1.0, 0.0};  // straight line
    rsse::State truth = rsse::State{0.0, 0.0, 0.0};

    const Eigen::Matrix3d P0 = Eigen::Matrix3d::Identity() * 100.0;  // large
    const Eigen::Matrix2d R = Eigen::Matrix2d::Identity() * 1e-8;    // near-exact
    rsse::ExtendedKalmanFilter ekf(truth, P0, Eigen::Matrix3d::Zero(), R);

    const double dt = 0.01;
    for (int k = 0; k < 500; ++k) {
        ekf.predict(u, dt);
        truth = euler.step(truth, u, dt);
        const rsse::Observation z{truth[0], truth[1]};  // exact position
        ekf.update(z);
    }
    EXPECT_NEAR(ekf.state()[0], truth[0], 1e-3);
    EXPECT_NEAR(ekf.state()[1], truth[1], 1e-3);
}
