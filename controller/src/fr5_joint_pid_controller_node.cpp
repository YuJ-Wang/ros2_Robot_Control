#include "fr5_sim_controller/joint_pid_controller.hpp"

#include <algorithm>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace
{
std::vector<double> get_or_declare_vector_parameter(
    rclcpp::Node& node,
    const std::string& name,
    const std::vector<double>& default_value)
{
  if (node.has_parameter(name))
  {
    return node.get_parameter(name).get_value<std::vector<double>>();
  }
  return node.declare_parameter<std::vector<double>>(name, default_value);
}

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

namespace fr5_sim_controller
{
class Fr5JointPidControllerNode : public rclcpp::Node
{
public:
  Fr5JointPidControllerNode()
  : rclcpp::Node("fr5_joint_pid_controller_node"),
    dof_(declare_parameter<int>("dof", 6)),
    controller_(static_cast<std::size_t>(dof_))
  {
    if (dof_ <= 0)
    {
      throw std::runtime_error("dof must be positive.");
    }

    const std::vector<double> default_kp = {80.0, 80.0, 60.0, 20.0, 15.0, 10.0};
    const std::vector<double> default_ki = {2.0, 2.0, 1.5, 0.5, 0.3, 0.2};
    const std::vector<double> default_kd = {20.0, 20.0, 15.0, 5.0, 4.0, 3.0};
    const std::vector<double> default_integral_limits = {0.5, 0.5, 0.5, 0.3, 0.3, 0.3};
    const std::vector<double> default_output_limits = {150.0, 150.0, 150.0, 30.0, 30.0, 30.0};

    auto kp = get_or_declare_vector_parameter(*this, "kp", default_kp);
    auto ki = get_or_declare_vector_parameter(*this, "ki", default_ki);
    auto kd = get_or_declare_vector_parameter(*this, "kd", default_kd);
    auto integral_limits =
        get_or_declare_vector_parameter(*this, "integral_limits", default_integral_limits);
    auto output_limits =
        get_or_declare_vector_parameter(*this, "output_limits", default_output_limits);

    validate_size(kp, "kp");
    validate_size(ki, "ki");
    validate_size(kd, "kd");
    validate_size(integral_limits, "integral_limits");
    validate_size(output_limits, "output_limits");

    controller_.set_gains(kp, ki, kd);
    controller_.set_integral_limits(integral_limits);
    controller_.set_output_limits(output_limits);

    desired_topic_ = get_or_declare_parameter<std::string>(*this, "desired_topic", "desired_q");
    current_topic_ = get_or_declare_parameter<std::string>(*this, "current_topic", "current_q");
    control_topic_ = get_or_declare_parameter<std::string>(*this, "control_topic", "joint_torque_cmd");
    estimated_velocity_topic_ =
        get_or_declare_parameter<std::string>(*this, "estimated_velocity_topic", "estimated_dq");
    control_period_ = get_or_declare_parameter<double>(*this, "control_period", 0.01);

    estimated_dq_.assign(static_cast<std::size_t>(dof_), 0.0);

    desired_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        desired_topic_,
        10,
        std::bind(&Fr5JointPidControllerNode::desired_callback, this, std::placeholders::_1));
    current_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        current_topic_,
        10,
        std::bind(&Fr5JointPidControllerNode::current_callback, this, std::placeholders::_1));

    control_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(control_topic_, 10);
    estimated_velocity_pub_ =
        create_publisher<std_msgs::msg::Float64MultiArray>(estimated_velocity_topic_, 10);

    timer_ = create_wall_timer(
        std::chrono::duration<double>(control_period_),
        std::bind(&Fr5JointPidControllerNode::control_step, this));

    RCLCPP_INFO(
        get_logger(),
        "FR5 torque PID controller ready. desired_topic=%s current_topic=%s torque_topic=%s",
        desired_topic_.c_str(),
        current_topic_.c_str(),
        control_topic_.c_str());
  }

private:
  void validate_size(const std::vector<double>& values, const std::string& name) const
  {
    if (values.size() != static_cast<std::size_t>(dof_))
    {
      throw std::runtime_error(name + " must contain exactly " + std::to_string(dof_) + " elements.");
    }
  }

  void desired_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
  {
    validate_size(msg->data, "desired_q message");
    desired_q_ = msg->data;
  }

  void current_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
  {
    validate_size(msg->data, "current_q message");

    const auto now = this->now();
    if (current_q_ && last_current_stamp_)
    {
      const double dt = (now - *last_current_stamp_).seconds();
      if (dt > 1e-6)
      {
        estimated_dq_.resize(static_cast<std::size_t>(dof_));
        for (std::size_t i = 0; i < estimated_dq_.size(); ++i)
        {
          estimated_dq_[i] = (msg->data[i] - (*current_q_)[i]) / dt;
        }
      }
    }
    else
    {
      estimated_dq_.assign(static_cast<std::size_t>(dof_), 0.0);
    }

    current_q_ = msg->data;
    last_current_stamp_ = now;

    std_msgs::msg::Float64MultiArray dq_msg;
    dq_msg.data = estimated_dq_;
    estimated_velocity_pub_->publish(dq_msg);
  }

  void control_step()
  {
    if (!desired_q_ || !current_q_)
    {
      return;
    }

    const auto joint_torque_cmd =
        controller_.compute(*desired_q_, *current_q_, estimated_dq_, control_period_);

    std_msgs::msg::Float64MultiArray msg;
    msg.data = joint_torque_cmd;
    control_pub_->publish(msg);
  }

  int dof_;
  JointPidController controller_;
  std::string desired_topic_;
  std::string current_topic_;
  std::string control_topic_;
  std::string estimated_velocity_topic_;
  double control_period_{0.01};

  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr desired_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr current_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr control_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr estimated_velocity_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::optional<std::vector<double>> desired_q_;
  std::optional<std::vector<double>> current_q_;
  std::vector<double> estimated_dq_;
  std::optional<rclcpp::Time> last_current_stamp_;
};
}  // namespace fr5_sim_controller

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  try
  {
    auto node = std::make_shared<fr5_sim_controller::Fr5JointPidControllerNode>();
    rclcpp::spin(node);
  }
  catch (const std::exception& e)
  {
    auto logger = rclcpp::get_logger("fr5_joint_pid_controller_node");
    RCLCPP_ERROR(logger, "Failed to start FR5 PID controller node: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
