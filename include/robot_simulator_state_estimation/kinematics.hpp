#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_KINEMATICS_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_KINEMATICS_HPP

#include <Eigen/Dense>
#include <cmath>

#include "robot_simulator_state_estimation/type.hpp"

namespace robot_simulator_state_estimation {

// Kinematics is the single source of truth for the continuous-time ODE
// of the robot: dx/dt = f(x, u). `derivative` evaluates f(x, u); `jacobian`
// returns the analytic Jacobian df/dx; `control_jacobian` returns the
// analytic Jacobian df/du. Integrators discretize these for numerical
// integration.
class Kinematics {
public:
    virtual ~Kinematics() = default;

    // Continuous-time dynamics f(x, u) evaluated at state x under control u.
    virtual State derivative(const State& state, const Control& control) const = 0;

    // Analytic Jacobian df/dx at state x under control u.
    virtual Eigen::Matrix3d jacobian(const State& state, const Control& control) const = 0;

    // Analytic control Jacobian df/du at state x under control u.
    virtual Eigen::Matrix<double,3,2> control_jacobian(const State& state, const Control& control) const = 0;
};

// Unicycle kinematics with control u = (v, omega):
//   dx/dt = v cos(theta)
//   dy/dt = v sin(theta)
//   dtheta/dt = omega
class UnicycleKinematics final : public Kinematics {
public:
    State derivative(const State& state, const Control& control) const override {
        const double v = control[0];
        const double w = control[1];
        const double theta = state[2];
        return State{v * std::cos(theta), v * std::sin(theta), w};
    }

    // Only the third column is nonzero:
    //   J(0, 2) = -v sin(theta)
    //   J(1, 2) =  v cos(theta)
    Eigen::Matrix3d jacobian(const State& state, const Control& control) const override {
        const double v = control[0];
        const double theta = state[2];
        Eigen::Matrix3d j = Eigen::Matrix3d::Zero();
        j(0, 2) = -v * std::sin(theta);
        j(1, 2) = v * std::cos(theta);
        return j;
    }

    // Control Jacobian df/du: [[cos(theta), 0], [sin(theta), 0], [0, 1]].
    Eigen::Matrix<double,3,2> control_jacobian(const State& state, const Control& /*control*/) const override {
        const double theta = state[2];
        Eigen::Matrix<double,3,2> g = Eigen::Matrix<double,3,2>::Zero();
        g(0, 0) = std::cos(theta);
        g(1, 0) = std::sin(theta);
        g(2, 1) = 1.0;
        return g;
    }
};

// Fixed linearization of UnicycleKinematics around theta = 0:
//   dx/dt = J(0) * x + f(0, u) = (v, v*theta, omega).
// The linearization does not move with the estimate: a filter built on this
// kinematics diverges from the true nonlinear motion as theta grows.
// `derivative` is the affine map (v, v*theta, omega); `jacobian` is the
// constant J(0) with J(0)(1, 2) = v, independent of the state.
class LinearizedUnicycleKinematics final : public Kinematics {
public:
    // J(0)*x + f(0, u) = (v, v*theta, omega).
    State derivative(const State& state, const Control& control) const override {
        const double v = control[0];
        const double w = control[1];
        return State{v, v * state[2], w};
    }

    // Constant J(0): only the third column is nonzero, J(0)(1, 2) = v.
    // Independent of the state (in particular of theta).
    Eigen::Matrix3d jacobian(const State& state, const Control& control) const override {
        const double v = control[0];
        Eigen::Matrix3d j = Eigen::Matrix3d::Zero();
        j(1, 2) = v;
        return j;
    }

    // Control Jacobian df/du: [[1, 0], [theta, 0], [0, 1]]. The (1, 0) entry
    // d(v*theta)/dv = theta is state-dependent, not a constant.
    Eigen::Matrix<double,3,2> control_jacobian(const State& state, const Control& /*control*/) const override {
        Eigen::Matrix<double,3,2> g = Eigen::Matrix<double,3,2>::Zero();
        g(0, 0) = 1.0;
        g(1, 0) = state[2];
        g(2, 1) = 1.0;
        return g;
    }
};

}

#endif