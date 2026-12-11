// The coarse simulation clock: /clock (Gazebo's, one sample per 4 ms physics
// step) passed on at most `rate_hz` times per second of simulation time on
// `output_topic`. Python nodes on simulation time take this one instead of
// /clock (remapped by the supervision's launch); C++ nodes keep /clock. See
// clock_throttle.hpp and docs/runtime-launch-and-node-graph.md.

#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

#include "iii_drone_simulation/clock_throttle.hpp"

namespace
{

class ClockThrottleNode : public rclcpp::Node
{
public:
  ClockThrottleNode()
  : Node("clock_throttle"),
    throttle_(static_cast<int64_t>(1e9 / declare_parameter<double>("rate_hz", 25.0)))
  {
    const auto input = declare_parameter<std::string>("input_topic", "/clock");
    const auto output = declare_parameter<std::string>("output_topic", "/simulation/clock_coarse");
    publisher_ = create_publisher<rosgraph_msgs::msg::Clock>(output, rclcpp::ClockQoS());
    subscription_ = create_subscription<rosgraph_msgs::msg::Clock>(
      input, rclcpp::ClockQoS(),
      [this](const rosgraph_msgs::msg::Clock & msg) {
        if (throttle_.Pass(rclcpp::Time(msg.clock).nanoseconds())) {
          publisher_->publish(msg);
        }
      });
    RCLCPP_INFO(
      get_logger(), "Coarse simulation clock: %s -> %s, one sample per %.1f ms of simulation time.",
      input.c_str(), output.c_str(), throttle_.period_ns() / 1e6);
  }

private:
  iii_drone_simulation::ClockThrottle throttle_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr publisher_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr subscription_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ClockThrottleNode>());
  rclcpp::shutdown();
  return 0;
}
