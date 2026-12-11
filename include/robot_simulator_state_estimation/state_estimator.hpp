#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_STATE_ESTIMATOR_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_STATE_ESTIMATOR_HPP

#include <Eigen/Dense>

#include "robot_simulator_state_estimation/type.hpp"

namespace robot_simulator_state_estimation {

// Abstract interface for state estimators. Implementations hold a state
// estimate and its covariance, and refine them over time: `predict` advances
// the estimate one step under a control input, `update` corrects it with an
// observation. The EKF and the linear KF (and future filters) are selected
// per experiment through this interface.
class StateEstimator {
public:
    virtual ~StateEstimator() = default;

    // Advances the estimate one step of length `dt` under `control`.
    virtual void predict(const Control& control, double dt) = 0;

    // Corrects the estimate with an observation.
    virtual void update(const Observation& observation) = 0;

    // Current state estimate (x, y, theta).
    virtual State state() const = 0;

    // Current estimate covariance.
    virtual Eigen::Matrix3d covariance() const = 0;
};

}  // namespace robot_simulator_state_estimation

#endif
