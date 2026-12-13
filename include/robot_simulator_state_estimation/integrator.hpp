#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_INTEGRATOR_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_INTEGRATOR_HPP

#include <Eigen/Dense>
#include <cmath>
#include <memory>

#include "robot_simulator_state_estimation/kinematics.hpp"
#include "robot_simulator_state_estimation/type.hpp"

namespace robot_simulator_state_estimation {

// An Integrator discretizes a continuous-time Kinematics for numerical
// integration: `step` advances the state by one step of size dt under a
// constant control, and `jacobian` returns the matching discrete-time
// state-transition Jacobian. Integrators do not wrap theta; angle handling
// belongs to the caller or to a model-specific layer.
class Integrator {
public:
    virtual ~Integrator() = default;

    // Advances state x by one step of size dt under constant control u.
    virtual State step(const State& state, const Control& control, double dt) const = 0;

    // Discrete-time state-transition Jacobian at (x, u) for step size dt.
    virtual Eigen::Matrix3d jacobian(const State& state, const Control& control, double dt) const = 0;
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
};

}

#endif
