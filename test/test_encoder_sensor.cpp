#include "robot_simulator_state_estimation/config.hpp"
#include "robot_simulator_state_estimation/encoder_sensor.hpp"
#include "robot_simulator_state_estimation/type.hpp"

#include <gtest/gtest.h>

namespace rsse = robot_simulator_state_estimation;

// The first observation has no previous state: it latches the state and returns zero counts.
TEST(EncoderSensorTest, FirstObservationIsZero) {
    rsse::EncoderSensor sensor(rsse::RobotConfig{0.05, 0.30, 500});
    rsse::State s; s << 0.0, 0.0, 0.0;
    const rsse::Observation obs = sensor.observe(s);
    EXPECT_DOUBLE_EQ(obs[0], 0.0);
    EXPECT_DOUBLE_EQ(obs[1], 0.0);
}

// Straight-line forward motion: both wheels turn equally.
// 0.02 m * 1591.549 counts/m = 31.83 -> round = 32.
TEST(EncoderSensorTest, StraightLineForwardMotion) {
    rsse::EncoderSensor sensor(rsse::RobotConfig{0.05, 0.30, 500});
    rsse::State prev; prev << 0.0, 0.0, 0.0;
    rsse::State curr; curr << 0.02, 0.0, 0.0;
    sensor.observe(prev);
    const rsse::Observation obs = sensor.observe(curr);
    EXPECT_DOUBLE_EQ(obs[0], 32.0);  // delta_C_L
    EXPECT_DOUBLE_EQ(obs[1], 32.0);  // delta_C_R
}

// Turning in place to the left (delta_theta > 0): the right (outer) wheel turns
// forward, the left (inner) wheel backward. delta_s = 0, delta_s_R = +(b/2)delta_theta.
// 0.0006 m * 1591.549 = 0.955 -> round = 1; left = -1.
TEST(EncoderSensorTest, TurnInPlaceLeftWheelBackward) {
    rsse::EncoderSensor sensor(rsse::RobotConfig{0.05, 0.30, 500});
    rsse::State prev; prev << 0.0, 0.0, 0.0;
    rsse::State curr; curr << 0.0, 0.0, 0.004;
    sensor.observe(prev);
    const rsse::Observation obs = sensor.observe(curr);
    EXPECT_DOUBLE_EQ(obs[0], -1.0);  // delta_C_L
    EXPECT_DOUBLE_EQ(obs[1], 1.0);   // delta_C_R
}

// Sub-count motion quantizes to zero (0.0001 m * 1591.549 = 0.159 -> round = 0).
TEST(EncoderSensorTest, SubCountMotionQuantizesToZero) {
    rsse::EncoderSensor sensor(rsse::RobotConfig{0.05, 0.30, 500});
    rsse::State prev; prev << 0.0, 0.0, 0.0;
    rsse::State curr; curr << 0.0001, 0.0, 0.0;
    sensor.observe(prev);
    const rsse::Observation obs = sensor.observe(curr);
    EXPECT_DOUBLE_EQ(obs[0], 0.0);
    EXPECT_DOUBLE_EQ(obs[1], 0.0);
}

// Heading wrap across the ±π boundary: prev θ=3.1, curr θ=-3.1 is a short
// forward rotation Δθ = normalize_angle(-6.2) = 2π - 6.2 ≈ +0.0832 rad, NOT
// the long backward rotation of ≈ -6.2 rad. With position fixed, chord = 0 so
// ds = 0; the wheel split gives ±(b/2)Δθ = ±0.012478 m, which at
// 5000/π ≈ 1591.549 counts/m is ±19.859 -> round = ±20. The unwrapped
// (long-way) Δθ would instead give ∓1480 counts, so these exact values only
// arise from the wrapped interpretation.
TEST(EncoderSensorTest, WrapsHeadingAcrossPiBoundary) {
    rsse::EncoderSensor sensor(rsse::RobotConfig{0.05, 0.30, 500});
    rsse::State prev; prev << 0.0, 0.0, 3.1;
    rsse::State curr; curr << 0.0, 0.0, -3.1;
    sensor.observe(prev);
    const rsse::Observation obs = sensor.observe(curr);
    EXPECT_DOUBLE_EQ(obs[0], -20.0);  // delta_C_L (inner wheel, backward)
    EXPECT_DOUBLE_EQ(obs[1], 20.0);   // delta_C_R (outer wheel, forward)
}