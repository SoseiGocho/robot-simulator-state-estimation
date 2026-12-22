#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_INTEGRATOR_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_INTEGRATOR_HPP

#include <Eigen/Dense>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

#include "robot_simulator_state_estimation/kinematics.hpp"
#include "robot_simulator_state_estimation/type.hpp"

namespace robot_simulator_state_estimation {

// An Integrator discretizes a continuous-time Kinematics for numerical
// integration: `step` advances the state by one step of size dt under a
// constant control, `jacobian` returns the matching discrete-time
// state-transition Jacobian, and `control_jacobian` returns the matching
// d(step)/du. Integrators do not wrap theta; angle handling
// belongs to the caller or to a model-specific layer.
class Integrator {
public:
    virtual ~Integrator() = default;

    // Advances state x by one step of size dt under constant control u.
    virtual State step(const State& state, const Control& control, double dt) const = 0;

    // Discrete-time state-transition Jacobian at (x, u) for step size dt.
    virtual Eigen::Matrix3d jacobian(const State& state, const Control& control, double dt) const = 0;

    // Discrete-time control Jacobian d(step)/du at (x, u) for step size dt.
    virtual Eigen::Matrix<double,3,2> control_jacobian(const State& state, const Control& control, double dt) const = 0;
};

// Euler is a generic Integrator that works with any Kinematics.
// The Jacobian is F = I + (df/dx)*dt.
class EulerIntegrator final : public Integrator {
public:
    explicit EulerIntegrator(std::unique_ptr<Kinematics> kinematics)
        : kinematics_(std::move(kinematics)) {}

    // Explicit Euler step: x + f(x, u) * dt.
    State step(const State& state, const Control& control, double dt) const override {
        return state + kinematics_->derivative(state, control) * dt;
    }

    Eigen::Matrix3d jacobian(const State& state, const Control& control, double dt) const override {
        return Eigen::Matrix3d::Identity() + kinematics_->jacobian(state, control) * dt;
    }

    // Control Jacobian: G = (df/du) * dt.
    Eigen::Matrix<double,3,2> control_jacobian(const State& state, const Control& control, double dt) const override {
        return kinematics_->control_jacobian(state, control) * dt;
    }

private:
    std::unique_ptr<Kinematics> kinematics_;
};

// RK4 is a generic Integrator that works with any Kinematics, using the
// classic 4-stage Runge-Kutta scheme:
//   k1 = f(x), k2 = f(x + dt/2*k1), k3 = f(x + dt/2*k2), k4 = f(x + dt*k3)
//   x1 = x + dt/6*(k1 + 2*k2 + 2*k3 + k4)
// The Jacobian is composed analytically via the chain rule (no numerical
// differentiation). With A_i = df/dx evaluated at stage i's state and
// J_i = d(stage-i increment)/dx:
//   J1 = A1
//   J2 = A2*(I + dt/2*J1)
//   J3 = A3*(I + dt/2*J2)
//   J4 = A4*(I + dt*J3)
//   F  = I + dt/6*(J1 + 2*J2 + 2*J3 + J4)
// theta is NOT wrapped.
class RK4Integrator final : public Integrator {
public:
    explicit RK4Integrator(std::unique_ptr<Kinematics> kinematics)
        : kinematics_(std::move(kinematics)) {}

    // Classic 4-stage Runge-Kutta step.
    State step(const State& state, const Control& control, double dt) const override {
        const State k1 = kinematics_->derivative(state, control);
        const State k2 = kinematics_->derivative(state + k1 * (dt / 2.0), control);
        const State k3 = kinematics_->derivative(state + k2 * (dt / 2.0), control);
        const State k4 = kinematics_->derivative(state + k3 * dt, control);
        return state + (k1 + k2 * 2.0 + k3 * 2.0 + k4) * (dt / 6.0);
    }

    // Analytic chain-rule Jacobian of the RK4 step. Each A_i is evaluated at
    // the same stage state used by `step`, so the composition matches the
    // discrete-time derivative of `step` exactly.
    Eigen::Matrix3d jacobian(const State& state, const Control& control, double dt) const override {
        const Eigen::Matrix3d identity = Eigen::Matrix3d::Identity();
        const State k1 = kinematics_->derivative(state, control);
        const State stage2 = state + k1 * (dt / 2.0);
        const State k2 = kinematics_->derivative(stage2, control);
        const State stage3 = state + k2 * (dt / 2.0);
        const State k3 = kinematics_->derivative(stage3, control);
        const State stage4 = state + k3 * dt;

        const Eigen::Matrix3d J1 = kinematics_->jacobian(state, control);
        const Eigen::Matrix3d J2 = kinematics_->jacobian(stage2, control) * (identity + (dt / 2.0) * J1);
        const Eigen::Matrix3d J3 = kinematics_->jacobian(stage3, control) * (identity + (dt / 2.0) * J2);
        const Eigen::Matrix3d J4 = kinematics_->jacobian(stage4, control) * (identity + dt * J3);
        return identity + (dt / 6.0) * (J1 + J2 * 2.0 + J3 * 2.0 + J4);
    }

    // Analytic chain-rule control Jacobian d(step)/du of the RK4 step, using
    // the same stage states as `step`. With B_i = df/du and A_i = df/dx at
    // stage i:
    //   C1 = B1
    //   C2 = A2*(dt/2*C1) + B2
    //   C3 = A3*(dt/2*C2) + B3
    //   C4 = A4*(dt*C3) + B4
    //   G  = dt/6*(C1 + 2*C2 + 2*C3 + C4)
    Eigen::Matrix<double,3,2> control_jacobian(const State& state, const Control& control, double dt) const override {
        const State k1 = kinematics_->derivative(state, control);
        const State stage2 = state + k1 * (dt / 2.0);
        const State k2 = kinematics_->derivative(stage2, control);
        const State stage3 = state + k2 * (dt / 2.0);
        const State k3 = kinematics_->derivative(stage3, control);
        const State stage4 = state + k3 * dt;

        const Eigen::Matrix<double,3,2> B1 = kinematics_->control_jacobian(state, control);
        const Eigen::Matrix<double,3,2> B2 = kinematics_->control_jacobian(stage2, control);
        const Eigen::Matrix<double,3,2> B3 = kinematics_->control_jacobian(stage3, control);
        const Eigen::Matrix<double,3,2> B4 = kinematics_->control_jacobian(stage4, control);
        const Eigen::Matrix3d A2 = kinematics_->jacobian(stage2, control);
        const Eigen::Matrix3d A3 = kinematics_->jacobian(stage3, control);
        const Eigen::Matrix3d A4 = kinematics_->jacobian(stage4, control);

        const Eigen::Matrix<double,3,2> C1 = B1;
        const Eigen::Matrix<double,3,2> C2 = A2 * (C1 * (dt / 2.0)) + B2;
        const Eigen::Matrix<double,3,2> C3 = A3 * (C2 * (dt / 2.0)) + B3;
        const Eigen::Matrix<double,3,2> C4 = A4 * (C3 * dt) + B4;
        return (C1 + C2 * 2.0 + C3 * 2.0 + C4) * (dt / 6.0);
    }

private:
    std::unique_ptr<Kinematics> kinematics_;
};

// Exact integrates the unicycle model with the closed-form arc solution for
// a constant control (v, omega) over dt. It does NOT use Kinematics: the
// unicycle arc is known analytically, so ExactIntegrator is unicycle-only
// and bypasses the generic derivative/jacobian path. theta is NOT wrapped.
//
// With z = omega*dt/2 and s = sinc(z):
//   x1     = x0 + v*dt*cos(theta + z)*s
//   y1     = y0 + v*dt*sin(theta + z)*s
//   theta1 = theta0 + omega*dt
// The Jacobian is analytic (no numerical differentiation):
//   F = [[1, 0, -v*dt*sin(theta + z)*s],
//        [0, 1,  v*dt*cos(theta + z)*s],
//        [0, 0, 1]]
class ExactIntegrator final : public Integrator {
public:
    // Closed-form unicycle arc step under constant control.
    State step(const State& state, const Control& control, double dt) const override {
        const double v = control[0];
        const double w = control[1];
        const double z = w * dt / 2.0;
        const double s = sinc(z);
        const double angle = state[2] + z;
        return State{state[0] + v * dt * std::cos(angle) * s,
                     state[1] + v * dt * std::sin(angle) * s,
                     state[2] + w * dt};
    }

    // Analytic discrete-time state-transition Jacobian of the arc step.
    Eigen::Matrix3d jacobian(const State& state, const Control& control, double dt) const override {
        const double v = control[0];
        const double w = control[1];
        const double z = w * dt / 2.0;
        const double s = sinc(z);
        const double angle = state[2] + z;
        Eigen::Matrix3d f = Eigen::Matrix3d::Identity();
        f(0, 2) = -v * dt * std::sin(angle) * s;
        f(1, 2) = v * dt * std::cos(angle) * s;
        return f;
    }

    // Analytic discrete-time control Jacobian d(step)/du of the arc step.
    // With z = omega*dt/2, s = sinc(z), angle = theta + z and
    // s' = ds/dz (see dsinc):
    //   G(0,0) = dt cos(angle) s,   G(0,1) = v dt^2/2 (-sin(angle) s + cos(angle) s')
    //   G(1,0) = dt sin(angle) s,   G(1,1) = v dt^2/2 ( cos(angle) s + sin(angle) s')
    //   G(2,0) = 0,                 G(2,1) = dt
    Eigen::Matrix<double,3,2> control_jacobian(const State& state, const Control& control, double dt) const override {
        const double v = control[0];
        const double w = control[1];
        const double z = w * dt / 2.0;
        const double s = sinc(z);
        const double sp = dsinc(z);
        const double angle = state[2] + z;
        Eigen::Matrix<double,3,2> g = Eigen::Matrix<double,3,2>::Zero();
        g(0, 0) = dt * std::cos(angle) * s;
        g(0, 1) = v * dt * dt / 2.0 * (-std::sin(angle) * s + std::cos(angle) * sp);
        g(1, 0) = dt * std::sin(angle) * s;
        g(1, 1) = v * dt * dt / 2.0 * (std::cos(angle) * s + std::sin(angle) * sp);
        g(2, 1) = dt;
        return g;
    }

private:
    // sinc(z) = sin(z)/z. For |z| < 1e-8 the Taylor expansion
    // 1 - z^2/6 + z^4/120 is used instead, avoiding the 0/0 singularity at
    // z = 0; the first omitted term is O(z^6), far below double precision.
    static double sinc(double z) {
        if (std::abs(z) < 1e-8) {
            const double z2 = z * z;
            return 1.0 - z2 / 6.0 + z2 * z2 / 120.0;
        }
        return std::sin(z) / z;
    }

    // ds/dz of sinc(z) = sin(z)/z: (z cos z - sin z)/z^2. For |z| < 1e-8 the
    // Taylor expansion -z/3 + z^3/30 is used, matching the sinc branch.
    static double dsinc(double z) {
        if (std::abs(z) < 1e-8) {
            const double z2 = z * z;
            return -z / 3.0 + z2 * z / 30.0;
        }
        return (z * std::cos(z) - std::sin(z)) / (z * z);
    }
};

// Builds the integrator selected by `name` ("euler" / "rk4" / "exact").
// "euler" and "rk4" wrap the given kinematics; "exact" ignores and discards
// it (ExactIntegrator is unicycle-only and needs no Kinematics). An unknown
// name throws std::invalid_argument.
inline std::unique_ptr<Integrator> create_integrator(const std::string& name, std::unique_ptr<Kinematics> kinematics) {
    if (name == "euler") {
        return std::make_unique<EulerIntegrator>(std::move(kinematics));
    }
    if (name == "rk4") {
        return std::make_unique<RK4Integrator>(std::move(kinematics));
    }
    if (name == "exact") {
        // kinematics is intentionally unused and discarded.
        return std::make_unique<ExactIntegrator>();
    }
    throw std::invalid_argument("create_integrator: unknown integrator '" + name + "'");
}

}

#endif
