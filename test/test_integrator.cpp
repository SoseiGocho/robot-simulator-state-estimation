#include "robot_simulator_state_estimation/integrator.hpp"
#include "robot_simulator_state_estimation/kinematics.hpp"
#include "robot_simulator_state_estimation/type.hpp"
#include <cmath>
#include <memory>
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
