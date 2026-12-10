// III's bench interlock rule for the simulated charger/gripper board (the same
// rule as Core's test/payload/test_bench_interlock.py).

#include <gtest/gtest.h>

#include <optional>
#include <string>
#include <vector>

#include <iii_drone_simulation/bench_interlock.hpp>

namespace bench = iii_drone::simulation::bench_interlock;

TEST(IIIBenchInterlock, BenchContextProblems)
{
  EXPECT_TRUE(bench::BenchContextProblem(std::nullopt, std::nullopt, std::vector<std::string>{}));
  const auto old = bench::BenchContextProblem(1, 3.0, std::vector<std::string>{});
  ASSERT_TRUE(old);
  EXPECT_NE(old->find("3.0 s old"), std::string::npos);
  EXPECT_EQ(
    bench::BenchContextProblem(3, 0.1, std::vector<std::string>{}),
    std::optional<std::string>("Core reports the aircraft on the cable"));
  EXPECT_TRUE(bench::BenchContextProblem(1, 0.1, std::nullopt));
  for (const std::string mode : {"reach_cable", "cable_charging", "leave_cable"}) {
    EXPECT_EQ(
      bench::BenchContextProblem(1, 0.1, std::vector<std::string>{"x", mode}),
      std::optional<std::string>("the cable mission mode " + mode + " is active"));
  }
  EXPECT_FALSE(bench::BenchContextProblem(1, 0.1, std::vector<std::string>{"field_hover"}));
  EXPECT_FALSE(bench::BenchContextProblem(2, 0.1, std::vector<std::string>{}));
}
