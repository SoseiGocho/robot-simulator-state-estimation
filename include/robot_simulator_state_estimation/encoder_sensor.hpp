#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_ENCODER_SENSOR_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_ENCODER_SENSOR_HPP

#include "robot_simulator_state_estimation/angle.hpp"
#include "robot_simulator_state_estimation/config.hpp"
#include "robot_simulator_state_estimation/type.hpp"

#include <cmath>
#include <optional>

namespace robot_simulator_state_estimation {

// Simulates wheel encoder sensors: the observation is the wheel tick
// increment (delta_C_L, delta_C_R) [count] reconstructed from the true
// trajectory motion. Stateful (keeps the most recently observed state and
// integrates the increments over time). Quantization (std::round) is the
// only noise; additive noise and slip are not implemented (see ADR
// 2026-12-22-encoder-odometry).
class EncoderSensor {
public:
    explicit EncoderSensor(const RobotConfig& robot) : robot_(robot) {}

    // Returns the quantized wheel tick increments for the motion from the
    // previously observed state to `state`, then latches `state` as the new
    // reference. The first call latches the state and returns zero counts.
    Observation observe(const State& state) {
        if (!prev_.has_value()) {
            prev_ = state;
            return Observation::Zero();
        }
        const double dtheta = detail::normalize_angle(state[2] - (*prev_)[2]);
        const double chord = std::hypot(state[0] - (*prev_)[0], state[1] - (*prev_)[1]);
        // Arc length at the body center: exact chord-to-arc conversion for a
        // uniform circular arc (converges to the chord for small dtheta).
        constexpr double kEps = 1e-9;
        double ds;
        if (std::abs(dtheta) < kEps) {
            ds = chord;
        } else {
            ds = chord * std::abs(dtheta) / (2.0 * std::sin(std::abs(dtheta) / 2.0));
        }
        // Wheel displacements: left turn (dtheta > 0) makes the right
        // (outer) wheel advance further.
        const double half_track = robot_.track_width / 2.0;
        const double ds_right = ds + half_track * dtheta;
        const double ds_left = ds - half_track * dtheta;
        // Quantize to tick counts: round gives +/-0.5 count quantization.
        constexpr double kPi = 3.14159265358979323846;
        const double counts_per_meter =
            robot_.counts_per_revolution / (2.0 * kPi * robot_.wheel_radius);
        Observation obs;
        obs[0] = std::round(ds_left * counts_per_meter);   // delta_C_L
        obs[1] = std::round(ds_right * counts_per_meter);  // delta_C_R
        prev_ = state;
        return obs;
    }

private:
    RobotConfig robot_;
    std::optional<State> prev_;
};

}  // namespace robot_simulator_state_estimation

#endif