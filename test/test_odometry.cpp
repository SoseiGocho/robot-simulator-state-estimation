#include "robot_simulator_state_estimation/config.hpp"
#include "robot_simulator_state_estimation/odometry.hpp"
#include "robot_simulator_state_estimation/type.hpp"

#include <gtest/gtest.h>

#include <stdexcept>

namespace rsse = robot_simulator_state_estimation;

// Local pi constant (M_PI is not declared under strict -std=c++20; the
// codebase convention, see encoder_sensor.hpp).
constexpr double kPi = 3.14159265358979323846;

// Straight ticks (both wheels equal): pure forward velocity, zero angular velocity.
// 32 counts * k = 32 * 0.00062832 = 0.02010 m over 0.02 s -> v = 1.00531 m/s.
TEST(OdometryTest, StraightTicksGiveForwardVelocity) {
    rsse::Odometry odom(rsse::RobotConfig{0.05, 0.30, 500}, 0.02);
    const rsse::Control u = odom.to_velocity(rsse::Observation{32.0, 32.0}, 0.02);
    EXPECT_NEAR(u[0], 1.00531, 1e-4);
    EXPECT_DOUBLE_EQ(u[1], 0.0);
}

// Pure rotation (left backward, right forward): zero velocity, nonzero omega.
// delta_s_R - delta_s_L = 2k, delta_theta = 2k/b, omega = 2k/(b*elapsed).
TEST(OdometryTest, RotationTicksGiveAngularVelocity) {
    rsse::Odometry odom(rsse::RobotConfig{0.05, 0.30, 500}, 0.02);
    const rsse::Control u = odom.to_velocity(rsse::Observation{-1.0, 1.0}, 0.02);
    EXPECT_DOUBLE_EQ(u[0], 0.0);
    EXPECT_NEAR(u[1], 2.0 * 0.00062832 / (0.30 * 0.02), 1e-5);
}

// Velocities scale inversely with elapsed time (same ticks over a longer interval).
TEST(OdometryTest, VelocityScalesWithElapsed) {
    rsse::Odometry odom(rsse::RobotConfig{0.05, 0.30, 500}, 0.02);
    const rsse::Control fast = odom.to_velocity(rsse::Observation{32.0, 32.0}, 0.02);
    const rsse::Control slow = odom.to_velocity(rsse::Observation{32.0, 32.0}, 0.04);
    EXPECT_DOUBLE_EQ(slow[0], fast[0] / 2.0);
    EXPECT_DOUBLE_EQ(slow[1], fast[1] / 2.0);
}

// Velocity covariance matches the hand-computed diag(a^2/6, c^2/6).
TEST(OdometryTest, VelocityCovarianceMatchesHandComputation) {
    rsse::Odometry odom(rsse::RobotConfig{0.05, 0.30, 500}, 0.02);
    const double k = 2.0 * kPi * 0.05 / 500.0;
    const double a = k / (2.0 * 0.02);
    const double c = k / (0.30 * 0.02);
    const Eigen::Matrix2d sigma_v = odom.velocity_covariance();
    EXPECT_NEAR(sigma_v(0, 0), a * a / 6.0, 1e-12);
    EXPECT_NEAR(sigma_v(1, 1), c * c / 6.0, 1e-12);
    EXPECT_DOUBLE_EQ(sigma_v(0, 1), 0.0);
    EXPECT_DOUBLE_EQ(sigma_v(1, 0), 0.0);
}

// Non-positive period or elapsed throws.
TEST(OdometryTest, ThrowsOnNonPositivePeriodOrElapsed) {
    EXPECT_THROW(rsse::Odometry(rsse::RobotConfig{0.05, 0.30, 500}, 0.0), std::invalid_argument);
    rsse::Odometry odom(rsse::RobotConfig{0.05, 0.30, 500}, 0.02);
    EXPECT_THROW(odom.to_velocity(rsse::Observation{1.0, 1.0}, 0.0), std::invalid_argument);
    EXPECT_THROW(odom.to_velocity(rsse::Observation{1.0, 1.0}, -1.0), std::invalid_argument);
}