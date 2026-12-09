#include "robot_simulator_state_estimation/observation_schedule.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

namespace rsse = robot_simulator_state_estimation;

// Time zero is always an observation time.
TEST(ObservationScheduleTest, TimeZeroIsAlwaysDue) {
    rsse::ObservationSchedule schedule(0.1);
    EXPECT_TRUE(schedule.due(0.0));
}

// A period equal to the step size observes at every step.
TEST(ObservationScheduleTest, PeriodEqualToStepSizeObservesEveryStep) {
    rsse::ObservationSchedule schedule(0.01);
    for (int k = 0; k <= 10; ++k) {
        EXPECT_TRUE(schedule.due(k * 0.01)) << "k=" << k;
    }
}

// A period of two step sizes observes every other step.
TEST(ObservationScheduleTest, PeriodOfTwoStepSizesObservesEveryOtherStep) {
    rsse::ObservationSchedule schedule(0.02);
    for (int k = 0; k <= 10; ++k) {
        EXPECT_EQ(schedule.due(k * 0.01), k % 2 == 0) << "k=" << k;
    }
}

// A period that is not a multiple of the step size observes at the first
// step at or after each boundary: the boundaries 0, 0.025, 0.05, 0.075,
// 0.1 are first reached at steps 0, 3, 5, 8, 10 (step size 0.01).
TEST(ObservationScheduleTest, PeriodNotMultipleOfStepSizeObservesFirstStepAfterBoundary) {
    rsse::ObservationSchedule schedule(0.025);
    const std::vector<int> due_steps = {0, 3, 5, 8, 10};
    for (int k = 0; k <= 10; ++k) {
        const bool expected =
            std::find(due_steps.begin(), due_steps.end(), k) != due_steps.end();
        EXPECT_EQ(schedule.due(k * 0.01), expected) << "k=" << k;
    }
}

// A period smaller than the step size observes at every step (boundaries
// that fall between two steps are skipped).
TEST(ObservationScheduleTest, PeriodSmallerThanStepSizeObservesEveryStep) {
    rsse::ObservationSchedule schedule(0.005);
    for (int k = 0; k <= 10; ++k) {
        EXPECT_TRUE(schedule.due(k * 0.01)) << "k=" << k;
    }
}

// Over a long run the observation count matches duration / period + 1
// exactly (no floating-point drift).
TEST(ObservationScheduleTest, LongRunObservesExactlyDurationOverPeriodPlusOne) {
    rsse::ObservationSchedule schedule(0.1);
    int count = 0;
    for (int k = 0; k <= 1000; ++k) {
        if (schedule.due(k * 0.01)) {
            ++count;
        }
    }
    EXPECT_EQ(count, 101);
}

// A non-positive or NaN period is a programming error and is rejected.
TEST(ObservationScheduleTest, InvalidPeriodThrows) {
    EXPECT_THROW(rsse::ObservationSchedule(0.0), std::invalid_argument);
    EXPECT_THROW(rsse::ObservationSchedule(-0.1), std::invalid_argument);
    EXPECT_THROW(rsse::ObservationSchedule{std::numeric_limits<double>::quiet_NaN()},
                 std::invalid_argument);
}