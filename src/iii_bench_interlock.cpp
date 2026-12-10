// III's bench interlock plugin for the simulated charger/gripper board
// (include/iii_drone_simulation/bench_interlock.hpp).

#include <chrono>
#include <optional>
#include <string>
#include <vector>

#include <iii_drone_interfaces/msg/combined_drone_awareness.hpp>
#include <iii_drone_interfaces/msg/mission_mode_status.hpp>
#include <magnetic_charger_gripper_sim/bench_interlock.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

#include <iii_drone_simulation/bench_interlock.hpp>

namespace iii_drone::simulation
{

namespace
{

double MonotonicSeconds()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

}  // namespace

class IIIBenchInterlock : public magnetic_charger_gripper_sim::BenchInterlock
{
public:
  void Initialize(rclcpp_lifecycle::LifecycleNode & node) override
  {
    awareness_sub_ = node.create_subscription<iii_drone_interfaces::msg::CombinedDroneAwareness>(
      "/control/maneuver_controller/combined_drone_awareness", 10,
      [this](const iii_drone_interfaces::msg::CombinedDroneAwareness::SharedPtr msg) {
        awareness_location_ = msg->drone_location;
        awareness_time_ = MonotonicSeconds();
      });
    mission_status_sub_ = node.create_subscription<iii_drone_interfaces::msg::MissionModeStatus>(
      "/mission/status", rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
      [this](const iii_drone_interfaces::msg::MissionModeStatus::SharedPtr msg) {
        std::vector<std::string> active;
        for (const auto & mode : msg->modes) {
          if (mode.active || mode.tree_running) {
            active.push_back(mode.mode_key);
          }
        }
        active_mission_modes_ = active;
      });
  }

  std::optional<std::string> Problem(double now) override
  {
    std::optional<double> awareness_age;
    if (awareness_time_) {
      awareness_age = now - *awareness_time_;
    }
    return bench_interlock::BenchContextProblem(awareness_location_, awareness_age, active_mission_modes_);
  }

private:
  rclcpp::Subscription<iii_drone_interfaces::msg::CombinedDroneAwareness>::SharedPtr awareness_sub_;
  rclcpp::Subscription<iii_drone_interfaces::msg::MissionModeStatus>::SharedPtr mission_status_sub_;
  std::optional<uint8_t> awareness_location_;
  std::optional<double> awareness_time_;
  std::optional<std::vector<std::string>> active_mission_modes_;
};

}  // namespace iii_drone::simulation

PLUGINLIB_EXPORT_CLASS(iii_drone::simulation::IIIBenchInterlock, magnetic_charger_gripper_sim::BenchInterlock)
