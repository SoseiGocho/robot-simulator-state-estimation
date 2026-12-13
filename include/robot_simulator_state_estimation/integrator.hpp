#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_INTEGRATOR_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_INTEGRATOR_HPP

#include <Eigen/Dense>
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

}

#endif
