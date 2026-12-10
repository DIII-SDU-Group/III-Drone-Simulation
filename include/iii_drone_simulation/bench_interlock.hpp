// III's bench interlock for the simulated charger/gripper board
// (magnetic_charger_gripper_sim): the C++ counterpart of Core's
// iii_drone_core/payload/bench_interlock.py, the same rule.
//
// The bench override (`iii payload gripper open --bench`) is refused while
// Core's drone awareness is missing or older than 2.5 s, while Core reports
// the aircraft on the cable, while the mission executor's status has not been
// received, or while a cable mission mode is active
// (docs/charger-gripper-safety.md, section 3). Supervision starts the
// simulated board with bench_interlock:=iii_drone_simulation/IIIBenchInterlock.

#pragma once

#include <cstdint>
#include <cstdio>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace iii_drone::simulation::bench_interlock
{

constexpr double kAwarenessMaxAgeS = 2.5;
constexpr uint8_t kDroneLocationOnCable = 3;  // CombinedDroneAwareness.DRONE_LOCATION_ON_CABLE

inline std::optional<std::string> BenchContextProblem(
  std::optional<uint8_t> awareness_location,
  std::optional<double> awareness_age_s,
  const std::optional<std::vector<std::string>> & active_mission_modes)
{
  if (!awareness_location || !awareness_age_s) {
    return std::string("Core's drone awareness has not been received, so the aircraft may be on the cable");
  }
  if (*awareness_age_s > kAwarenessMaxAgeS) {
    char buffer[160];
    std::snprintf(
      buffer, sizeof(buffer), "Core's drone awareness is %.1f s old, so the aircraft may be on the cable",
      *awareness_age_s);
    return std::string(buffer);
  }
  if (*awareness_location == kDroneLocationOnCable) {
    return std::string("Core reports the aircraft on the cable");
  }
  if (!active_mission_modes) {
    return std::string("the mission executor's status has not been received");
  }
  static const std::set<std::string> kCableModes{"reach_cable", "cable_charging", "leave_cable"};
  std::string active;
  for (const auto & mode : *active_mission_modes) {
    if (kCableModes.count(mode)) {
      active += (active.empty() ? "" : ", ") + mode;
    }
  }
  if (!active.empty()) {
    return "the cable mission mode " + active + " is active";
  }
  return std::nullopt;
}

}  // namespace iii_drone::simulation::bench_interlock
