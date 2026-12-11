// Which /clock samples the coarse simulation clock passes on (no ROS).
//
// Gazebo publishes /clock at every physics step (4 ms: 250 Hz). Every node on
// simulation time handles each sample; for a Python node that is most of a
// core. The coarse clock passes on at most one sample per `period` of
// simulation time, so a consumer still sees simulation time advance, in
// steps of `period` (at a real-time factor below 1 the steps come less often
// in wall time, never coarser in simulation time).
#pragma once

#include <cstdint>
#include <optional>

namespace iii_drone_simulation
{

class ClockThrottle
{
public:
  explicit ClockThrottle(int64_t period_ns)
  : period_ns_(period_ns > 0 ? period_ns : 1) {}

  // True when the sample at `time_ns` (simulation time) is passed on: the
  // first one, one at least `period` after the last passed on, and one that
  // goes back in time (a simulation reset or restart starts over).
  bool Pass(int64_t time_ns)
  {
    if (!last_ns_ || time_ns < *last_ns_ || time_ns - *last_ns_ >= period_ns_) {
      last_ns_ = time_ns;
      return true;
    }
    return false;
  }

  int64_t period_ns() const {return period_ns_;}

private:
  int64_t period_ns_;
  std::optional<int64_t> last_ns_;
};

}  // namespace iii_drone_simulation
