#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_GPS_SENSOR_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_GPS_SENSOR_HPP

#include "robot_simulator_state_estimation/type.hpp"

namespace robot_simulator_state_estimation {

// Simulates an ideal GPS position sensor: the observation is the robot's
// true (x, y) position, without noise. Observation noise is applied
// separately through a NoiseModel (see noise_model.hpp), which keeps this
// class stateless and lets the noise be configured per experiment.
class GpsSensor {
public:
    // Returns the true (x, y) position for `state`. Theta is ignored.
    Observation observe(const State& state) const {
        Observation obs;
        obs[0] = state[0];
        obs[1] = state[1];
        return obs;
    }
};

}  // namespace robot_simulator_state_estimation

#endif