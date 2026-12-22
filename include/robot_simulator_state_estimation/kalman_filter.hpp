#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_KALMAN_FILTER_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_KALMAN_FILTER_HPP

#include <Eigen/Dense>
#include <memory>

#include "robot_simulator_state_estimation/angle.hpp"
#include "robot_simulator_state_estimation/integrator.hpp"
#include "robot_simulator_state_estimation/state_estimator.hpp"
#include "robot_simulator_state_estimation/type.hpp"

namespace robot_simulator_state_estimation {

// Kalman filter for the (x, y, theta) state with an injectable Integrator
// (default: Euler over the unicycle kinematics). Prediction advances the
// state with the filter's Integrator and propagates the covariance with the
// Jacobian F from the Integrator's jacobian, evaluated at the pre-prediction
// estimate: P = F P F^T + Q, where Q is rebuilt from the process-noise
// spectral density on every predict call as Q = diag(q^2 * dt) plus the
// control noise G * Sigma_u * G^T (G the Integrator's control Jacobian at
// the same evaluation point; Sigma_u is zero by default and carries the
// encoder-quantization velocity covariance when odometry is fused). The
// update is the standard linear Kalman update for the position observation
// model h(x) = (x, y).
class KalmanFilter final : public StateEstimator {
public:
    // `initial_state`, `initial_covariance`, `process_noise_density`,
    // `observation_covariance` and `control_covariance` are copied.
    // `process_noise_density` holds the per-axis noise spectral densities
    // (q_x, q_y, q_theta) on its diagonal; only the diagonal entries are
    // used. `observation_covariance` is the observation-noise covariance R;
    // it may be zero for exact observations. `control_covariance` is the
    // control-noise covariance Sigma_u added to Q as G * Sigma_u * G^T; it
    // defaults to zero, which leaves Q process-noise-only. Ownership of
    // `integrator` is transferred to the filter; when omitted, an Euler
    // integrator over the unicycle kinematics is used.
    KalmanFilter(const State& initial_state,
                 const Eigen::Matrix3d& initial_covariance,
                 const Eigen::Matrix3d& process_noise_density,
                 const Eigen::Matrix2d& observation_covariance,
                 std::unique_ptr<Integrator> integrator =
                     std::make_unique<EulerIntegrator>(
                         std::make_unique<UnicycleKinematics>()),
                 const Eigen::Matrix2d& control_covariance =
                     Eigen::Matrix2d::Zero())
        : x_(initial_state),
          P_(initial_covariance),
          q_density_(process_noise_density),
          R_(observation_covariance),
          control_covariance_(control_covariance),
          integrator_(std::move(integrator)) {}

    void predict(const Control& control, double dt) override {
        // Q = diag(q^2 * dt) from the spectral density.
        const Eigen::Matrix3d q_sq = q_density_.cwiseAbs2();
        Eigen::Matrix3d Q = Eigen::Matrix3d::Zero();
        Q(0, 0) = q_sq(0, 0) * dt;
        Q(1, 1) = q_sq(1, 1) * dt;
        Q(2, 2) = q_sq(2, 2) * dt;

        // Jacobians of the integrator's step at the pre-prediction estimate,
        // then advance the state. Integrators do not wrap theta, so the
        // heading is wrapped explicitly after the step.
        const Eigen::Matrix3d F = integrator_->jacobian(x_, control, dt);
        const Eigen::Matrix<double, 3, 2> G =
            integrator_->control_jacobian(x_, control, dt);
        // Control noise (encoder quantization via odometry fusion):
        // Q += G * Sigma_u * G^T. With the default Sigma_u = 0 this adds
        // exactly zero, leaving Q bit-identical to the process-noise-only
        // matrix.
        Q += G * control_covariance_ * G.transpose();
        x_ = integrator_->step(x_, control, dt);
        x_[2] = detail::normalize_angle(x_[2]);
        P_ = F * P_ * F.transpose() + Q;
    }

    void update(const Observation& observation) override {
        // Position observation model h(x) = (x, y).
        Eigen::Matrix<double, 2, 3> H = Eigen::Matrix<double, 2, 3>::Zero();
        H(0, 0) = 1.0;
        H(1, 1) = 1.0;

        const Observation innovation = observation - H * x_;
        const Eigen::Matrix2d S = H * P_ * H.transpose() + R_;
        // K = P H^T S^-1 without inverting S: solve S K^T = H P (S and P are
        // symmetric) with a complete orthogonal decomposition. This stays well
        // defined for singular S (e.g. R = 0 with an exactly-known initial
        // position): the minimum-norm solution gives K = 0, so the state and
        // covariance stay unchanged when there is no uncertainty to trade.
        const Eigen::Matrix<double, 3, 2> K =
            S.completeOrthogonalDecomposition().solve(H * P_).transpose();
        x_ += K * innovation;
        P_ = (Eigen::Matrix3d::Identity() - K * H) * P_;
        P_ = 0.5 * (P_ + P_.transpose());  // symmetrize against round-off
        x_[2] = detail::normalize_angle(x_[2]);
    }

    State state() const override { return x_; }

    Eigen::Matrix3d covariance() const override { return P_; }

private:
    State x_;
    Eigen::Matrix3d P_;
    Eigen::Matrix3d q_density_;  // spectral density (diagonal)
    Eigen::Matrix2d R_;
    Eigen::Matrix2d control_covariance_;  // control noise Sigma_u (diagonal in practice)
    std::unique_ptr<Integrator> integrator_;
};

}  // namespace robot_simulator_state_estimation

#endif