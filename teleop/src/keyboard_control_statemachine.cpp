#include <chrono>
#include <optional>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace
{
template <typename T>
T get_or_declare_parameter(
    rclcpp::Node& node,
    const std::string& name,
    const T& default_value)
{
  if (node.has_parameter(name))
  {
    return node.get_parameter(name).get_value<T>();
  }
  return node.declare_parameter<T>(name, default_value);
}
}  // namespace

namespace fr5_teleop
{
class KeyboardControlStateMachine : public rclcpp::Node
{
public:
  KeyboardControlStateMachine()
  : rclcpp::Node("keyboard_control_statemachine")
  {
    target_topic_ = get_or_declare_parameter<std::string>(*this, "target_topic", "desired_q");
    control_topic_ =
        get_or_declare_parameter<std::string>(*this, "control_topic", "keyboard_control_active");
    hold_timeout_ = get_or_declare_parameter<double>(*this, "hold_timeout", 0.20);
    check_period_ = get_or_declare_parameter<double>(*this, "check_period", 0.02);

    target_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        target_topic_,
        10,
        std::bind(&KeyboardControlStateMachine::target_callback, this, std::placeholders::_1));
    control_pub_ = create_publisher<std_msgs::msg::Bool>(control_topic_, 10);
    timer_ = create_wall_timer(
        std::chrono::duration<double>(check_period_),
        std::bind(&KeyboardControlStateMachine::timer_callback, this));

    publish_state(false);

    RCLCPP_INFO(
        get_logger(),
        "keyboard_control_statemachine ready. target_topic=%s control_topic=%s hold_timeout=%.3f",
        target_topic_.c_str(),
        control_topic_.c_str(),
        hold_timeout_);
  }

private:
  void target_callback(const std_msgs::msg::Float64MultiArray::SharedPtr)
  {
    last_target_time_ = now();
    if (!motion_active_)
    {
      motion_active_ = true;
      publish_state(true);
    }
  }

  void timer_callback()
  {
    if (!motion_active_ || !last_target_time_)
    {
      return;
    }

    if ((now() - *last_target_time_).seconds() > hold_timeout_)
    {
      motion_active_ = false;
      last_target_time_.reset();
      publish_state(false);
    }
  }

  void publish_state(bool active)
  {
    std_msgs::msg::Bool msg;
    msg.data = active;
    control_pub_->publish(msg);
  }

  std::string target_topic_;
  std::string control_topic_;
  double hold_timeout_{0.20};
  double check_period_{0.02};
  bool motion_active_{false};
  std::optional<rclcpp::Time> last_target_time_;

  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr target_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr control_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace fr5_teleop

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  try
  {
    auto node = std::make_shared<fr5_teleop::KeyboardControlStateMachine>();
    rclcpp::spin(node);
  }
  catch (const std::exception& e)
  {
    auto logger = rclcpp::get_logger("keyboard_control_statemachine");
    RCLCPP_ERROR(logger, "keyboard_control_statemachine failed: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
