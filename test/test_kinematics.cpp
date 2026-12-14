#include "robot_simulator_state_estimation/kinematics.hpp"
#include "robot_simulator_state_estimation/type.hpp"

#include <cmath>

#include <gtest/gtest.h>

namespace rsse = robot_simulator_state_estimation;

namespace {

constexpr double kPi = 3.14159265358979323846;

}  // namespace

// derivative at theta=0: f = (v, 0, w) exactly.
TEST(UnicycleKinematicsTest, DerivativeAtZeroTheta) {
    rsse::UnicycleKinematics k;
    const rsse::State expected{2.0, 0.0, 0.5};  // v=2, w=0.5, theta=0
    EXPECT_TRUE(k.derivative(rsse::State{0.0, 0.0, 0.0}, rsse::Control{2.0, 0.5}).isApprox(expected, 1e-12));
}

// derivative at theta=pi/2: f = (v cos, v sin, w) ~ (0, v, w).
TEST(UnicycleKinematicsTest, DerivativeAtHalfPiTheta) {
    rsse::UnicycleKinematics k;
    const rsse::State expected{0.0, 2.0, 0.5};
    EXPECT_TRUE(k.derivative(rsse::State{0.0, 0.0, kPi / 2}, rsse::Control{2.0, 0.5}).isApprox(expected, 1e-12));
}

// jacobian has only the third column nonzero: J(0,2) = -v sin(theta), J(1,2) = v cos(theta).
TEST(UnicycleKinematicsTest, JacobianAtZeroTheta) {
    rsse::UnicycleKinematics k;
    Eigen::Matrix3d expected = Eigen::Matrix3d::Zero();
    expected(1, 2) = 2.0;  // v cos(0) = 2
    EXPECT_TRUE(k.jacobian(rsse::State{0.0, 0.0, 0.0}, rsse::Control{2.0, 0.5}).isApprox(expected, 1e-12));
}

TEST(UnicycleKinematicsTest, JacobianAtHalfPiTheta) {
    rsse::UnicycleKinematics k;
    Eigen::Matrix3d expected = Eigen::Matrix3d::Zero();
    expected(0, 2) = -2.0;  // -v sin(pi/2) = -2
    EXPECT_TRUE(k.jacobian(rsse::State{0.0, 0.0, kPi / 2}, rsse::Control{2.0, 0.5}).isApprox(expected, 1e-12));
}

// LinearizedUnicycleKinematics: derivative = J(0)*x + f(0, u) = (v, v*theta, w).
TEST(LinearizedUnicycleKinematicsTest, DerivativeIsAffineLinearization) {
    rsse::LinearizedUnicycleKinematics k;
    // x = (1, 2, 0.7), u = (v=2, w=0.5): derivative = (2, 2*0.7, 0.5) = (2, 1.4, 0.5).
    EXPECT_TRUE(k.derivative(rsse::State{1.0, 2.0, 0.7}, rsse::Control{2.0, 0.5})
                    .isApprox(rsse::State{2.0, 1.4, 0.5}, 1e-12));
}

// jacobian is the constant J(0) = [0,0,0; 0,0,v; 0,0,0]: it depends on v but
// not on the state (in particular, evaluated at theta = 0.7 it equals the
// theta = 0 value), which is what keeps the KF's linearization fixed.
TEST(LinearizedUnicycleKinematicsTest, JacobianIsConstantInState) {
    rsse::LinearizedUnicycleKinematics k;
    Eigen::Matrix3d expected = Eigen::Matrix3d::Zero();
    expected(1, 2) = 2.0;  // v = 2
    const rsse::Control u{2.0, 0.5};
    EXPECT_TRUE(k.jacobian(rsse::State{1.0, 2.0, 0.7}, u).isApprox(expected, 1e-12));
    EXPECT_TRUE(k.jacobian(rsse::State::Zero(), u).isApprox(expected, 1e-12));
}