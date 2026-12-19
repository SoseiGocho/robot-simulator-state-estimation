#include "robot_simulator_state_estimation/config.hpp"
#include "robot_simulator_state_estimation/integrator.hpp"
#include "robot_simulator_state_estimation/kinematics.hpp"
#include "robot_simulator_state_estimation/noise_model.hpp"
#include "robot_simulator_state_estimation/rng_streams.hpp"
#include "robot_simulator_state_estimation/state_estimator_factory.hpp"
#include "robot_simulator_state_estimation/type.hpp"

#include <memory>
#include <stdexcept>
#include <string>

#include <gtest/gtest.h>

namespace rsse = robot_simulator_state_estimation;

namespace {

constexpr double kTol = 1e-12;

}  // namespace

// --- create_state_estimator ---

// type "ekf" builds a filter that predicts with the default RK4 integrator
// over the unicycle kinematics; type "kf" predicts with RK4 over the fixed
// theta = 0 linearization. Behavior-based (no dynamic_cast): with omega != 0
// the nonlinear and linearized steps differ, so each type is pinned by its
// step match against an explicitly constructed integrator.
TEST(StateEstimatorFactoryTest, BuildsFilterByType) {
    const rsse::State x0{0.0, 0.0, 0.5};
    const rsse::Control u{1.0, 0.5};  // omega != 0 distinguishes the models
    const double dt = 0.01;

    rsse::EstimatorConfig ekf_config;
    ekf_config.type = "ekf";
    const auto ekf = rsse::create_state_estimator(ekf_config, x0,
                                                  Eigen::Matrix2d::Zero());
    rsse::RK4Integrator unicycle_rk4(std::make_unique<rsse::UnicycleKinematics>());
    rsse::State expected = x0;
    for (int k = 0; k < 10; ++k) {
        ekf->predict(u, dt);
        expected = unicycle_rk4.step(expected, u, dt);
        EXPECT_TRUE(ekf->state().isApprox(expected, kTol));
    }

    rsse::EstimatorConfig kf_config;
    kf_config.type = "kf";
    const auto kf = rsse::create_state_estimator(kf_config, x0,
                                                 Eigen::Matrix2d::Zero());
    rsse::RK4Integrator linearized_rk4(
        std::make_unique<rsse::LinearizedUnicycleKinematics>());
    expected = x0;
    for (int k = 0; k < 10; ++k) {
        kf->predict(u, dt);
        expected = linearized_rk4.step(expected, u, dt);
        EXPECT_TRUE(kf->state().isApprox(expected, kTol));
    }
}

// Explicit integrator "euler" restores the old fixed behavior: EKF predicts
// with Euler over the unicycle kinematics; KF with Euler over the linearized
// model (hand-computed first step pinned as well).
TEST(StateEstimatorFactoryTest, BuildsFilterWithExplicitEulerIntegrator) {
    const rsse::State x0{0.0, 0.0, 0.5};
    const rsse::Control u{1.0, 0.5};  // omega != 0 distinguishes the models
    const double dt = 0.01;

    rsse::EstimatorConfig ekf_config;
    ekf_config.type = "ekf";
    ekf_config.integrator = "euler";
    const auto ekf = rsse::create_state_estimator(ekf_config, x0,
                                                  Eigen::Matrix2d::Zero());
    rsse::EulerIntegrator unicycle_euler(std::make_unique<rsse::UnicycleKinematics>());
    rsse::State expected = x0;
    for (int k = 0; k < 10; ++k) {
        ekf->predict(u, dt);
        expected = unicycle_euler.step(expected, u, dt);
        EXPECT_TRUE(ekf->state().isApprox(expected, kTol));
    }

    rsse::EstimatorConfig kf_config;
    kf_config.type = "kf";
    kf_config.integrator = "euler";
    const auto kf = rsse::create_state_estimator(kf_config, x0,
                                                 Eigen::Matrix2d::Zero());
    // Hand-computed first step on the linearized model:
    // derivative = (v, v*theta, omega) = (1, 0.5, 0.5);
    // x1 = 0 + 1*0.01 = 0.01, y1 = 0 + 0.5*0.01 = 0.005,
    // theta1 = 0.5 + 0.5*0.01 = 0.505.
    kf->predict(u, dt);
    EXPECT_TRUE(kf->state().isApprox(rsse::State{0.01, 0.005, 0.505}, kTol));
    rsse::EulerIntegrator linearized_euler(
        std::make_unique<rsse::LinearizedUnicycleKinematics>());
    expected = linearized_euler.step(x0, u, dt);
    for (int k = 1; k < 10; ++k) {
        kf->predict(u, dt);
        expected = linearized_euler.step(expected, u, dt);
        EXPECT_TRUE(kf->state().isApprox(expected, kTol));
    }
}

// "ekf" + "exact" is an allowed combination: the filter predicts with the
// closed-form unicycle arc (omega != 0, 10 steps).
TEST(StateEstimatorFactoryTest, BuildsEkfWithExactIntegrator) {
    const rsse::State x0{0.0, 0.0, 0.5};
    const rsse::Control u{1.0, 0.5};  // omega != 0 distinguishes the arc
    const double dt = 0.01;

    rsse::EstimatorConfig config;
    config.type = "ekf";
    config.integrator = "exact";
    const auto estimator = rsse::create_state_estimator(config, x0,
                                                        Eigen::Matrix2d::Zero());
    rsse::ExactIntegrator exact;
    rsse::State expected = x0;
    for (int k = 0; k < 10; ++k) {
        estimator->predict(u, dt);
        expected = exact.step(expected, u, dt);
        EXPECT_TRUE(estimator->state().isApprox(expected, kTol));
    }
}

// "kf" + "exact" throws std::invalid_argument at the factory (defense in
// depth; the user-facing rejection is owned by config validation).
TEST(StateEstimatorFactoryTest, KfWithExactIntegratorThrows) {
    rsse::EstimatorConfig config;
    config.type = "kf";
    config.integrator = "exact";
    EXPECT_THROW(rsse::create_state_estimator(config, rsse::State::Zero(),
                                              Eigen::Matrix2d::Zero()),
                 std::invalid_argument);
}

// An unknown integrator name throws std::invalid_argument (from
// create_integrator).
TEST(StateEstimatorFactoryTest, UnknownIntegratorThrows) {
    rsse::EstimatorConfig config;
    config.integrator = "midpoint";
    EXPECT_THROW(rsse::create_state_estimator(config, rsse::State::Zero(),
                                              Eigen::Matrix2d::Zero()),
                 std::invalid_argument);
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
    const rsse::GaussianNoise noise(0.2, rsse::rng_stream_names::gps_gaussian_x,
                                    rsse::rng_stream_names::gps_gaussian_y);  // covariance = 0.04 * I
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
    const rsse::GaussianNoise noise(0.2, rsse::rng_stream_names::gps_gaussian_x,
                                    rsse::rng_stream_names::gps_gaussian_y);
    std::string warning;
    const Eigen::Matrix2d R = rsse::derive_observation_covariance(est, &noise, warning);
    EXPECT_TRUE(R.isApprox(0.04 * Eigen::Matrix2d::Identity(), 1e-12));  // GPS fallback
    EXPECT_FALSE(warning.empty());
}