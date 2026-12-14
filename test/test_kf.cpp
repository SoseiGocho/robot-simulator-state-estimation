#include "robot_simulator_state_estimation/config.hpp"
#include "robot_simulator_state_estimation/extended_kalman_filter.hpp"
#include "robot_simulator_state_estimation/integrator.hpp"
#include "robot_simulator_state_estimation/linear_kalman_filter.hpp"
#include "robot_simulator_state_estimation/noise_model.hpp"
#include "robot_simulator_state_estimation/state_estimator_factory.hpp"
#include "robot_simulator_state_estimation/type.hpp"

#include <cmath>
#include <memory>
#include <stdexcept>

#include <gtest/gtest.h>

namespace rsse = robot_simulator_state_estimation;

namespace {

constexpr double kTol = 1e-12;
constexpr double kPi = 3.14159265358979323846;

}  // namespace

// Predict-only (Q = 0, no update): a straight line (v=1, w=0, theta=0) gives
// x growing by v*dt per step, y and theta unchanged.
TEST(LinearKalmanFilterTest, PredictStraightLine) {
    rsse::LinearKalmanFilter kf(rsse::State::Zero(), Eigen::Matrix3d::Identity(),
                                Eigen::Matrix3d::Zero(), Eigen::Matrix2d::Zero());
    const rsse::Control u{1.0, 0.0};
    for (int k = 1; k <= 10; ++k) {
        kf.predict(u, 0.01);
        EXPECT_DOUBLE_EQ(kf.state()[0], 0.01 * k);
        EXPECT_DOUBLE_EQ(kf.state()[1], 0.0);
        EXPECT_DOUBLE_EQ(kf.state()[2], 0.0);
    }
}

// Covariance propagates as P = F_lin P F_lin^T + Q with the fixed theta=0
// linearization: F_lin does not depend on the current estimate.
TEST(LinearKalmanFilterTest, CovariancePropagation) {
    const rsse::State x0{0.0, 0.0, 0.5};
    Eigen::Matrix3d P0;
    P0 << 4.0, 1.0, 0.0,
          1.0, 2.0, 0.5,
          0.0, 0.5, 3.0;
    Eigen::Matrix3d q_density = Eigen::Matrix3d::Zero();
    q_density(0, 0) = 0.1;
    q_density(1, 1) = 0.2;
    q_density(2, 2) = 0.3;
    rsse::LinearKalmanFilter kf(x0, P0, q_density, Eigen::Matrix2d::Zero());

    const double dt = 0.1;
    const rsse::Control u{1.0, 0.0};  // v = 1; w only enters b

    // Fixed linearization at theta = 0 (independent of x0[2] = 0.5):
    // F_lin = [1, 0, 0; 0, 1, v dt; 0, 0, 1], b = [v dt, 0, w dt].
    Eigen::Matrix3d F_lin;
    F_lin << 1.0, 0.0, 0.0,
             0.0, 1.0, 1.0 * dt,
             0.0, 0.0, 1.0;
    // Q = diag(q^2 * dt) from the spectral density.
    Eigen::Matrix3d Q = Eigen::Matrix3d::Zero();
    Q(0, 0) = 0.1 * 0.1 * dt;
    Q(1, 1) = 0.2 * 0.2 * dt;
    Q(2, 2) = 0.3 * 0.3 * dt;

    kf.predict(u, dt);
    // Mean: x = F_lin x0 + b = (v dt, v dt theta0, theta0) = (0.1, 0.05, 0.5).
    EXPECT_TRUE(kf.state().isApprox(rsse::State{0.1, 0.05, 0.5}, kTol));
    const Eigen::Matrix3d expected = F_lin * P0 * F_lin.transpose() + Q;
    EXPECT_TRUE(kf.covariance().isApprox(expected, kTol));
}

// The default integrator is Euler over the linearized model: with omega != 0
// the y-step carries the v*dt*theta term exactly as the hand-computed Euler
// step (RK4 would differ by dt^2*v*omega/2), pinning the default integrator.
TEST(LinearKalmanFilterTest, DefaultIntegratorIsEulerOnLinearizedModel) {
    const rsse::State x0{0.0, 0.0, 0.5};
    rsse::LinearKalmanFilter kf(x0, Eigen::Matrix3d::Identity(),
                                Eigen::Matrix3d::Zero(), Eigen::Matrix2d::Zero());
    const rsse::Control u{1.0, 0.5};  // omega != 0 distinguishes Euler from RK4
    const double dt = 0.01;
    // Hand-computed Euler step on the linearized model:
    // derivative = (v, v*theta, omega) = (1, 0.5, 0.5);
    // x1 = 0 + 1*0.01 = 0.01, y1 = 0 + 0.5*0.01 = 0.005, theta1 = 0.5 + 0.5*0.01 = 0.505.
    kf.predict(u, dt);
    EXPECT_TRUE(kf.state().isApprox(rsse::State{0.01, 0.005, 0.505}, kTol));
}

// Theta stays wrapped into [-pi, pi] even after many turning steps: the linear
// model adds w*dt to theta without bound, so predict must wrap it.
TEST(LinearKalmanFilterTest, ThetaStaysWrapped) {
    rsse::LinearKalmanFilter kf(rsse::State::Zero(), Eigen::Matrix3d::Identity(),
                                Eigen::Matrix3d::Zero(), Eigen::Matrix2d::Zero());
    // w = 0.2 rad/s sweeps 4 rad over 2000 steps, so the run crosses the
    // +pi wrap boundary once (unwrapped theta would reach 4 rad).
    const rsse::Control u{1.0, 0.2};
    const double dt = 0.01;
    double previous_theta = 0.0;
    bool wrapped = false;
    for (int k = 1; k <= 2000; ++k) {
        kf.predict(u, dt);
        const double theta = kf.state()[2];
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
TEST(LinearKalmanFilterTest, DivergesFromNonlinearButStaysFinite) {
    rsse::ExactIntegrator exact;
    const rsse::Control u{1.0, 0.2};  // turning: theta reaches ~2 rad in 10 s
    rsse::State truth = rsse::State::Zero();
    rsse::LinearKalmanFilter kf(rsse::State::Zero(), Eigen::Matrix3d::Identity(),
                                Eigen::Matrix3d::Zero(), Eigen::Matrix2d::Zero());
    const double dt = 0.01;
    double gap_when_theta_large = 0.0;
    bool captured = false;
    for (int k = 1; k <= 1000; ++k) {
        kf.predict(u, dt);
        truth = exact.step(truth, u, dt);
        if (!captured && truth[2] > 0.5) {
            gap_when_theta_large = (kf.state() - truth).norm();
            captured = true;
        }
    }
    const double final_gap = (kf.state() - truth).norm();
    EXPECT_TRUE(captured);
    EXPECT_GT(final_gap, gap_when_theta_large);  // divergence keeps growing
    EXPECT_GT(final_gap, 1.0);                   // clearly separated by t = 10 s
    EXPECT_TRUE(kf.covariance().allFinite());
}

// The KF uses the Integrator injected via the constructor (here Euler over the
// nonlinear unicycle kinematics instead of the default linearized model): with
// omega != 0 the nonlinear step differs from the linearized one, so this guards
// the injection path.
TEST(LinearKalmanFilterTest, PredictMatchesInjectedUnicycleEuler) {
    const rsse::State x0{0.0, 0.0, 0.0};
    rsse::LinearKalmanFilter kf(x0, Eigen::Matrix3d::Identity(),
                                Eigen::Matrix3d::Zero(), Eigen::Matrix2d::Zero(),
                                std::make_unique<rsse::EulerIntegrator>(
                                    std::make_unique<rsse::UnicycleKinematics>()));
    rsse::EulerIntegrator euler(std::make_unique<rsse::UnicycleKinematics>());
    const rsse::Control u{1.0, 0.5};  // omega != 0 distinguishes nonlinear from linearized
    rsse::State expected = x0;
    for (int k = 0; k < 50; ++k) {
        kf.predict(u, 0.01);
        expected = euler.step(expected, u, 0.01);
        EXPECT_TRUE(kf.state().isApprox(expected, kTol));
    }
}

// With the same Integrator injected, the KF and the EKF run identical predict
// and update code: the two filters differ only in their default Kinematics.
TEST(LinearKalmanFilterTest, MatchesEKFWithSameIntegrator) {
    const rsse::State x0{0.3, -0.2, 0.4};
    Eigen::Matrix3d P0;
    P0 << 4.0, 1.0, 0.0,
          1.0, 2.0, 0.5,
          0.0, 0.5, 3.0;
    Eigen::Matrix3d q_density = Eigen::Matrix3d::Zero();
    q_density(0, 0) = 0.1;
    q_density(1, 1) = 0.2;
    q_density(2, 2) = 0.3;
    Eigen::Matrix2d R;
    R << 0.25, 0.0, 0.0, 0.25;
    rsse::LinearKalmanFilter kf(x0, P0, q_density, R,
                                std::make_unique<rsse::EulerIntegrator>(
                                    std::make_unique<rsse::UnicycleKinematics>()));
    rsse::ExtendedKalmanFilter ekf(x0, P0, q_density, R,
                                   std::make_unique<rsse::EulerIntegrator>(
                                       std::make_unique<rsse::UnicycleKinematics>()));
    const rsse::Control u{1.0, 0.5};
    const rsse::Observation z{0.5, -0.1};
    for (int k = 0; k < 20; ++k) {
        kf.predict(u, 0.01);
        ekf.predict(u, 0.01);
        kf.update(z);
        ekf.update(z);
    }
    EXPECT_TRUE(kf.state().isApprox(ekf.state(), kTol));
    EXPECT_TRUE(kf.covariance().isApprox(ekf.covariance(), kTol));
}

// Update with an exact observation and R = 0 leaves the state unchanged and
// keeps covariance finite.
TEST(LinearKalmanFilterTest, ExactObservationZeroNoise) {
    rsse::LinearKalmanFilter kf(rsse::State{1.0, 2.0, 0.3},
                                Eigen::Matrix3d::Identity(),
                                Eigen::Matrix3d::Zero(), Eigen::Matrix2d::Zero());
    const rsse::Observation z{1.0, 2.0};  // h(x) = (x, y) = (1, 2)
    kf.update(z);
    EXPECT_TRUE(kf.state().isApprox(rsse::State{1.0, 2.0, 0.3}, kTol));
    EXPECT_TRUE(kf.covariance().allFinite());
}

// A singular innovation covariance must not produce NaN (same guard as the
// EKF): with the observed axes exactly known (zero x/y variance in P0) and
// R = 0, S = H P H^T + R is zero; the minimum-norm solution keeps K = 0.
TEST(LinearKalmanFilterTest, SingularInnovationCovarianceStaysFinite) {
    Eigen::Matrix3d P0 = Eigen::Matrix3d::Zero();
    P0(2, 2) = 1.0;  // theta variance only; observed axes exactly known
    rsse::LinearKalmanFilter kf(rsse::State{1.0, 2.0, 0.3}, P0,
                                Eigen::Matrix3d::Zero(), Eigen::Matrix2d::Zero());
    const rsse::Observation z{5.0, -3.0};  // disagrees with the state
    kf.update(z);
    EXPECT_TRUE(kf.state().allFinite());
    EXPECT_TRUE(kf.state().isApprox(rsse::State{1.0, 2.0, 0.3}, kTol));
    EXPECT_TRUE(kf.covariance().allFinite());
}

// Update reduces covariance and moves the state toward the observation.
TEST(LinearKalmanFilterTest, UpdateCorrectsTowardObservation) {
    Eigen::Matrix2d R;
    R << 0.25, 0.0, 0.0, 0.25;
    rsse::LinearKalmanFilter kf(rsse::State{0.0, 0.0, 0.0},
                                Eigen::Matrix3d::Identity(),
                                Eigen::Matrix3d::Zero(), R);
    const rsse::Observation z{1.0, 0.0};
    kf.update(z);
    // S = H P H^T + R = 1.25 I, K = P H^T S^-1 = diag(0.8, 0.8, 0) on the
    // observed axes, so x += K nu = (0.8, 0, 0) and P = (I - KH) P =
    // diag(0.2, 0.2, 1): the observed axes shrink, theta is untouched.
    EXPECT_TRUE(kf.state().isApprox(rsse::State{0.8, 0.0, 0.0}, kTol));
    Eigen::Matrix3d expected_P = Eigen::Matrix3d::Zero();
    expected_P(0, 0) = 0.2;
    expected_P(1, 1) = 0.2;
    expected_P(2, 2) = 1.0;
    EXPECT_TRUE(kf.covariance().isApprox(expected_P, kTol));
}

// --- create_state_estimator ---

// type "ekf" builds an ExtendedKalmanFilter; type "kf" builds a
// LinearKalmanFilter.
TEST(StateEstimatorFactoryTest, BuildsFilterByType) {
    rsse::EstimatorConfig config;
    config.type = "ekf";
    const auto ekf = rsse::create_state_estimator(config, rsse::State::Zero(),
                                                  Eigen::Matrix2d::Zero());
    EXPECT_NE(dynamic_cast<const rsse::ExtendedKalmanFilter*>(ekf.get()), nullptr);
    config.type = "kf";
    const auto kf = rsse::create_state_estimator(config, rsse::State::Zero(),
                                                 Eigen::Matrix2d::Zero());
    EXPECT_NE(dynamic_cast<const rsse::LinearKalmanFilter*>(kf.get()), nullptr);
}

// The factory sets the initial covariance from p0_* (diag(p0^2)).
TEST(StateEstimatorFactoryTest, SetsInitialCovariance) {
    rsse::EstimatorConfig config;  // p0_x=1.0, p0_y=1.0, p0_theta=0.5
    config.p0_x = 1.0; config.p0_y = 1.0; config.p0_theta = 0.5;
    const auto estimator = rsse::create_state_estimator(config, rsse::State::Zero(),
                                                        Eigen::Matrix2d::Zero());
    const Eigen::Matrix3d expected =
        (Eigen::Vector3d() << 1.0, 1.0, 0.25).finished().asDiagonal();
    EXPECT_TRUE(estimator->covariance().isApprox(expected, 1e-12));
}

// An unknown type throws std::invalid_argument.
TEST(StateEstimatorFactoryTest, UnknownTypeThrows) {
    rsse::EstimatorConfig config;
    config.type = "particle";
    EXPECT_THROW(rsse::create_state_estimator(config, rsse::State::Zero(),
                                              Eigen::Matrix2d::Zero()),
                 std::invalid_argument);
}

// --- derive_observation_covariance ---

// Both r_x and r_y set: R = diag(r_x^2, r_y^2), no warning.
TEST(DeriveObservationCovarianceTest, ExplicitBothComponents) {
    rsse::EstimatorConfig est;
    est.r_x = 0.5; est.r_y = 0.3;
    std::string warning = "sentinel";
    const Eigen::Matrix2d R = rsse::derive_observation_covariance(est, nullptr, warning);
    EXPECT_DOUBLE_EQ(R(0, 0), 0.25);
    EXPECT_DOUBLE_EQ(R(1, 1), 0.09);
    EXPECT_DOUBLE_EQ(R(0, 1), 0.0);
    EXPECT_TRUE(warning.empty());
}

// Neither set + GPS noise present: R = gps_noise->covariance(), no warning.
TEST(DeriveObservationCovarianceTest, FallbackToGpsNoise) {
    rsse::EstimatorConfig est;  // r_x / r_y unset
    const rsse::GaussianNoise noise(0.2);  // covariance = 0.04 * I
    std::string warning = "sentinel";
    const Eigen::Matrix2d R = rsse::derive_observation_covariance(est, &noise, warning);
    EXPECT_TRUE(R.isApprox(0.04 * Eigen::Matrix2d::Identity(), 1e-12));
    EXPECT_TRUE(warning.empty());
}

// Neither set + no GPS noise: R = 0, no warning.
TEST(DeriveObservationCovarianceTest, FallbackToZero) {
    rsse::EstimatorConfig est;
    std::string warning = "sentinel";
    const Eigen::Matrix2d R = rsse::derive_observation_covariance(est, nullptr, warning);
    EXPECT_TRUE(R.isApprox(Eigen::Matrix2d::Zero(), 1e-12));
    EXPECT_TRUE(warning.empty());
}

// Only r_x set: falls back to GPS covariance and sets the warning.
TEST(DeriveObservationCovarianceTest, PartialRSetsWarning) {
    rsse::EstimatorConfig est;
    est.r_x = 0.5;  // r_y unset
    const rsse::GaussianNoise noise(0.2);
    std::string warning;
    const Eigen::Matrix2d R = rsse::derive_observation_covariance(est, &noise, warning);
    EXPECT_TRUE(R.isApprox(0.04 * Eigen::Matrix2d::Identity(), 1e-12));  // GPS fallback
    EXPECT_FALSE(warning.empty());
}
