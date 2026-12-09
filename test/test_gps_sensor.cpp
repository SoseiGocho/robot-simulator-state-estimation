#include "robot_simulator_state_estimation/gps_sensor.hpp"
#include "robot_simulator_state_estimation/type.hpp"

#include <gtest/gtest.h>

namespace rsse = robot_simulator_state_estimation;

namespace {

constexpr double kPi = 3.14159265358979323846;

}  // namespace

// The observation is the exact true position (the sensor adds no noise).
TEST(GpsSensorTest, ObservationMatchesTruePosition) {
    rsse::GpsSensor sensor;
    const rsse::State state{3.5, -2.25, 0.7};

    const rsse::Observation obs = sensor.observe(state);

    EXPECT_DOUBLE_EQ(obs[0], 3.5);
    EXPECT_DOUBLE_EQ(obs[1], -2.25);
}

// Theta does not influence the observation.
TEST(GpsSensorTest, ObservationIgnoresTheta) {
    rsse::GpsSensor sensor;

    const rsse::Observation obs_a = sensor.observe(rsse::State{1.0, 2.0, 0.0});
    const rsse::Observation obs_b = sensor.observe(rsse::State{1.0, 2.0, kPi});

    EXPECT_DOUBLE_EQ(obs_a[0], obs_b[0]);
    EXPECT_DOUBLE_EQ(obs_a[1], obs_b[1]);
}

// Negative and large coordinates are handled exactly.
TEST(GpsSensorTest, ObservationHandlesNegativeAndLargeCoordinates) {
    rsse::GpsSensor sensor;

    const rsse::Observation neg = sensor.observe(rsse::State{-1000.0, -250.5, 0.0});
    EXPECT_DOUBLE_EQ(neg[0], -1000.0);
    EXPECT_DOUBLE_EQ(neg[1], -250.5);

    const rsse::Observation far = sensor.observe(rsse::State{1.0e6, -1.0e6, 0.0});
    EXPECT_DOUBLE_EQ(far[0], 1.0e6);
    EXPECT_DOUBLE_EQ(far[1], -1.0e6);
}