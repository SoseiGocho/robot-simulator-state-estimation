#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_ODOMETRY_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_ODOMETRY_HPP

#include "robot_simulator_state_estimation/config.hpp"
#include "robot_simulator_state_estimation/type.hpp"

#include <Eigen/Dense>
#include <stdexcept>

namespace robot_simulator_state_estimation {

// Converts wheel encoder tick increments (delta_C_L, delta_C_R) into body
// velocity (v, omega): the exact inverse of Plan A's forward transform,
// without rounding. Stateless. The velocity covariance is precomputed from
// quantization of +/-0.5 count (uniform, variance 1/12 count^2) over the
// nominal period T; its reflection into Q uses the nominal-period
// approximation (ADR 2026-12-22-encoder-odometry). to_velocity uses the
// actual elapsed time, not the nominal period.
class Odometry {
public:
    // `period` is the nominal encoder sampling period T [s]. Throws
    // std::invalid_argument if it is zero, negative, or NaN.
    explicit Odometry(const RobotConfig& robot, double period) : robot_(robot) {
        if (!(period > 0.0)) {
            throw std::invalid_argument("Odometry: period must be positive");
        }
        // Displacement per tick [m]: wheel circumference / counts per revolution.
        constexpr double kPi = 3.14159265358979323846;
        k_ = 2.0 * kPi * robot_.wheel_radius / robot_.counts_per_revolution;
        // Jacobian coefficients: v = (ds_R + ds_L) / 2 / T gives a = k / (2T);
        // omega = (ds_R - ds_L) / b / T gives c = k / (bT).
        const double a = k_ / (2.0 * period);
        const double c = k_ / (robot_.track_width * period);
        // Sigma_v = J * Sigma_tick * J^T with Sigma_tick = (1/12) I and
        // J = [[a, a], [-c, c]]. The left/right quantization errors are
        // independent uniform, so the result is diag(a^2/6, c^2/6).
        sigma_v_ << a * a / 6.0, 0.0,
                    0.0, c * c / 6.0;
    }

    // Converts the tick increments `ticks` accumulated over `elapsed` seconds
    // into the mean body velocity (v, omega) [m/s, rad/s]. Throws
    // std::invalid_argument if `elapsed` is zero, negative, or NaN.
    Control to_velocity(const Observation& ticks, double elapsed) const {
        if (!(elapsed > 0.0)) {
            throw std::invalid_argument("Odometry: elapsed must be positive");
        }
        // Arc-length displacements of the two wheels [m].
        const double ds_right = ticks[1] * k_;  // delta_C_R
        const double ds_left = ticks[0] * k_;   // delta_C_L
        // Body-center arc length and heading change.
        const double ds = (ds_right + ds_left) / 2.0;
        const double dtheta = (ds_right - ds_left) / robot_.track_width;
        Control u;
        u[0] = ds / elapsed;
        u[1] = dtheta / elapsed;
        return u;
    }

    // Velocity covariance from tick quantization [m^2/s^2, rad^2/s^2].
    Eigen::Matrix2d velocity_covariance() const { return sigma_v_; }

private:
    RobotConfig robot_;
    double k_ = 0.0;  // displacement per tick [m]
    Eigen::Matrix2d sigma_v_ = Eigen::Matrix2d::Zero();
};

}  // namespace robot_simulator_state_estimation

#endif