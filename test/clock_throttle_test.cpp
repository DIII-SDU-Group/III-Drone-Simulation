// The coarse simulation clock's sample selection (clock_throttle.hpp).

#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "iii_drone_simulation/clock_throttle.hpp"

using iii_drone_simulation::ClockThrottle;

namespace
{
constexpr int64_t kMs = 1000000;

std::vector<int64_t> Passed(ClockThrottle & throttle, int64_t from_ms, int64_t to_ms, int64_t step_ms)
{
  std::vector<int64_t> out;
  for (int64_t t = from_ms; t <= to_ms; t += step_ms) {
    if (throttle.Pass(t * kMs)) {
      out.push_back(t);
    }
  }
  return out;
}
}  // namespace

TEST(ClockThrottle, PassesOneSamplePerPeriodOfSimulationTime)
{
  ClockThrottle throttle(40 * kMs);  // 25 Hz
  // Gazebo's 4 ms steps over one second: 25 samples, 40 ms apart.
  const auto passed = Passed(throttle, 0, 996, 4);
  ASSERT_EQ(passed.size(), 25u);
  for (size_t i = 1; i < passed.size(); ++i) {
    EXPECT_EQ(passed[i] - passed[i - 1], 40);
  }
}

TEST(ClockThrottle, StepsThatDoNotDivideThePeriodNeverStretchIt)
{
  ClockThrottle throttle(40 * kMs);
  const auto passed = Passed(throttle, 0, 2000, 6);
  for (size_t i = 1; i < passed.size(); ++i) {
    EXPECT_GE(passed[i] - passed[i - 1], 40);
    EXPECT_LT(passed[i] - passed[i - 1], 46);  // at most one step late
  }
}

TEST(ClockThrottle, ARestartedSimulationStartsOver)
{
  ClockThrottle throttle(40 * kMs);
  EXPECT_TRUE(throttle.Pass(5000 * kMs));
  EXPECT_FALSE(throttle.Pass(5004 * kMs));
  EXPECT_TRUE(throttle.Pass(0));            // back in time: a new simulation
  EXPECT_FALSE(throttle.Pass(4 * kMs));
  EXPECT_TRUE(throttle.Pass(40 * kMs));
}

TEST(ClockThrottle, ANonPositivePeriodPassesEverySample)
{
  ClockThrottle throttle(0);
  EXPECT_TRUE(throttle.Pass(0));
  EXPECT_TRUE(throttle.Pass(1));
  EXPECT_TRUE(throttle.Pass(2));
}
