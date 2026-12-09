#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_OBSERVATION_SCHEDULE_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_OBSERVATION_SCHEDULE_HPP

#include <cmath>
#include <stdexcept>

namespace robot_simulator_state_estimation {

// Decides when a sensor with a fixed sampling period should observe, given
// the simulation times of successive steps. An observation is due at the
// first step time at or after each sampling boundary k * period
// (k = 0, 1, ...); time 0 is always due. If the period is smaller than the
// step size, the sensor observes at every step. Times passed to due() must
// be non-decreasing.
class ObservationSchedule {
public:
    // `period` is the sampling period [s] and must be positive. Throws
    // std::invalid_argument if period is zero, negative, or NaN.
    explicit ObservationSchedule(double period) : period_(period) {
        if (!(period > 0.0)) {
            throw std::invalid_argument("ObservationSchedule: period must be positive");
        }
    }

    // Returns true if an observation is due at time `t`, and advances the
    // internal state. Call once per step time, in non-decreasing order.
    bool due(double t) {
        // A small absolute tolerance absorbs floating-point error so that a
        // step time that should land exactly on a boundary is not missed.
        constexpr double kTolerance = 1e-9;
        const long boundary = static_cast<long>(std::floor((t + kTolerance) / period_));
        if (boundary <= last_boundary_) {
            return false;
        }
        last_boundary_ = boundary;
        return true;
    }

private:
    double period_;
    long last_boundary_ = -1;
};

}  // namespace robot_simulator_state_estimation

#endif