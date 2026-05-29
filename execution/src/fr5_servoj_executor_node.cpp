#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "robot.h"

namespace
{
constexpr std::size_t kDof = 6;
constexpr std::array<double, kDof> kDefaultLowerLimits = {
    -3.0543, -4.6251, -2.8274, -4.6251, -3.0543, -3.0543};
constexpr std::array<double, kDof> kDefaultUpperLimits = {
    3.0543, 1.4835, 2.8274, 1.4835, 3.0543, 3.0543};
constexpr std::array<double, kDof> kDefaultStepLimits = {
    0.08, 0.08, 0.08, 0.10, 0.10, 0.10};

template <typename T>
T get_or_declare_parameter(rclcpp::Node& node, const std::string& name, const T& default_value)
{
  if (node.has_parameter(name))
  {
    return node.get_parameter(name).get_value<T>();
  }
  return node.declare_parameter<T>(name, default_value);
}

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
}  // namespace

namespace fr5_sdk_execution
{
class Fr5ServoJExecutorNode : public rclcpp::Node
{
public:
  Fr5ServoJExecutorNode()
  : rclcpp::Node("fr5_servoj_executor_node")
  {
    controller_ip_ =
        get_or_declare_parameter<std::string>(*this, "controller_ip", "192.168.58.2");
    desired_topic_ =
        get_or_declare_parameter<std::string>(*this, "desired_topic", "desired_q");
    current_q_topic_ =
        get_or_declare_parameter<std::string>(*this, "current_q_topic", "current_q");
    current_dq_topic_ =
        get_or_declare_parameter<std::string>(*this, "current_dq_topic", "current_dq");
    command_period_ = get_or_declare_parameter<double>(*this, "command_period", 0.008);
    feedback_period_ = get_or_declare_parameter<double>(*this, "feedback_period", 0.008);
    command_timeout_ = get_or_declare_parameter<double>(*this, "command_timeout", 0.2);
    max_step_per_cycle_ = get_or_declare_vector_parameter(
        *this,
        "max_step_per_cycle",
        std::vector<double>(kDefaultStepLimits.begin(), kDefaultStepLimits.end()));
    lower_limits_ = get_or_declare_vector_parameter(
        *this,
        "lower_limits",
        std::vector<double>(kDefaultLowerLimits.begin(), kDefaultLowerLimits.end()));
    upper_limits_ = get_or_declare_vector_parameter(
        *this,
        "upper_limits",
        std::vector<double>(kDefaultUpperLimits.begin(), kDefaultUpperLimits.end()));

    validate_size(max_step_per_cycle_, "max_step_per_cycle");
    validate_size(lower_limits_, "lower_limits");
    validate_size(upper_limits_, "upper_limits");

    robot_ = std::make_unique<FRRobot>();
    const errno_t rpc_code = robot_->RPC(controller_ip_.c_str());
    if (rpc_code != 0)
    {
      throw std::runtime_error("FRRobot RPC connection failed with code " + std::to_string(rpc_code));
    }

    read_current_joint_positions(current_q_);
    desired_q_ = current_q_;
    prev_q_ = current_q_;
    estimated_dq_.assign(kDof, 0.0);

    const errno_t start_code = robot_->ServoMoveStart(0);
    if (start_code != 0)
    {
      throw std::runtime_error("ServoMoveStart failed with code " + std::to_string(start_code));
    }
    servo_started_ = true;

    desired_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        desired_topic_,
        10,
        std::bind(&Fr5ServoJExecutorNode::desired_callback, this, std::placeholders::_1));
    current_q_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(current_q_topic_, 10);
    current_dq_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(current_dq_topic_, 10);

    command_timer_ = create_wall_timer(
        std::chrono::duration<double>(command_period_),
        std::bind(&Fr5ServoJExecutorNode::command_step, this));
    feedback_timer_ = create_wall_timer(
        std::chrono::duration<double>(feedback_period_),
        std::bind(&Fr5ServoJExecutorNode::publish_feedback, this));

    RCLCPP_INFO(
        get_logger(),
        "FR5 ServoJ executor ready. desired_topic=%s current_q_topic=%s current_dq_topic=%s controller_ip=%s command_period=%.4f",
        desired_topic_.c_str(),
        current_q_topic_.c_str(),
        current_dq_topic_.c_str(),
        controller_ip_.c_str(),
        command_period_);
  }

  ~Fr5ServoJExecutorNode() override
  {
    if (robot_ && servo_started_)
    {
      const errno_t stop_code = robot_->ServoMoveEnd(0);
      if (stop_code != 0)
      {
        RCLCPP_WARN(
            get_logger(),
            "ServoMoveEnd returned non-zero code during shutdown: %d",
            stop_code);
      }
      servo_started_ = false;
    }

    if (robot_)
    {
      robot_->CloseRPC();
    }
  }

private:
  void validate_size(const std::vector<double>& values, const std::string& name) const
  {
    if (values.size() != kDof)
    {
      throw std::runtime_error(name + " must contain exactly 6 elements.");
    }
  }

  void desired_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
  {
    validate_size(msg->data, "desired_q");
    desired_q_ = msg->data;
    last_desired_stamp_ = now();
  }

  void read_current_joint_positions(std::vector<double>& q)
  {
    JointPos joint_pos;
    const errno_t code = robot_->GetActualJointPosDegree(1, &joint_pos);
    if (code != 0)
    {
      throw std::runtime_error("GetActualJointPosDegree failed with code " + std::to_string(code));
    }

    q.resize(kDof);
    for (std::size_t i = 0; i < kDof; ++i)
    {
      q[i] = joint_pos.jPos[i] / 180.0 * M_PI;
    }
  }

  std::vector<double> build_safe_command() const
  {
    std::vector<double> command = current_q_;
    const bool has_recent_desired =
        last_desired_stamp_ &&
        (now() - *last_desired_stamp_).seconds() <= command_timeout_;
    const std::vector<double>& target = has_recent_desired ? desired_q_ : current_q_;

    for (std::size_t i = 0; i < kDof; ++i)
    {
      const double clipped_target = std::clamp(target[i], lower_limits_[i], upper_limits_[i]);
      const double delta = std::clamp(
          clipped_target - current_q_[i],
          -max_step_per_cycle_[i],
          max_step_per_cycle_[i]);
      command[i] = std::clamp(current_q_[i] + delta, lower_limits_[i], upper_limits_[i]);
    }
    return command;
  }

  void command_step()
  {
    try
    {
      read_current_joint_positions(current_q_);
    }
    catch (const std::exception& e)
    {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "Feedback read failed before ServoJ command: %s", e.what());
      return;
    }

    const std::vector<double> command_q = build_safe_command();

    JointPos cmd{};
    ExaxisPos extcmd{0, 0, 0, 0};
    for (std::size_t i = 0; i < kDof; ++i)
    {
      cmd.jPos[i] = static_cast<float>(command_q[i] / M_PI * 180.0);
    }

    const errno_t code = robot_->ServoJ(&cmd, &extcmd, 0.0f, 0.0f, static_cast<float>(command_period_), 0.0f, 0.0f);
    if (code != 0)
    {
      RCLCPP_WARN_THROTTLE(
          get_logger(),
          *get_clock(),
          2000,
          "ServoJ returned non-zero code: %d",
          code);
    }
  }

  void publish_feedback()
  {
    try
    {
      read_current_joint_positions(current_q_);
    }
    catch (const std::exception& e)
    {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "Feedback read failed: %s", e.what());
      return;
    }

    const rclcpp::Time stamp = now();
    if (last_feedback_stamp_)
    {
      const double dt = (stamp - *last_feedback_stamp_).seconds();
      if (dt > 1e-6)
      {
        for (std::size_t i = 0; i < kDof; ++i)
        {
          estimated_dq_[i] = (current_q_[i] - prev_q_[i]) / dt;
        }
      }
    }

    prev_q_ = current_q_;
    last_feedback_stamp_ = stamp;

    std_msgs::msg::Float64MultiArray q_msg;
    q_msg.data = current_q_;
    current_q_pub_->publish(q_msg);

    std_msgs::msg::Float64MultiArray dq_msg;
    dq_msg.data = estimated_dq_;
    current_dq_pub_->publish(dq_msg);
  }

  std::string controller_ip_;
  std::string desired_topic_;
  std::string current_q_topic_;
  std::string current_dq_topic_;
  double command_period_{0.008};
  double feedback_period_{0.008};
  double command_timeout_{0.2};
  std::vector<double> max_step_per_cycle_;
  std::vector<double> lower_limits_;
  std::vector<double> upper_limits_;

  std::unique_ptr<FRRobot> robot_;
  bool servo_started_{false};

  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr desired_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr current_q_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr current_dq_pub_;
  rclcpp::TimerBase::SharedPtr command_timer_;
  rclcpp::TimerBase::SharedPtr feedback_timer_;

  std::vector<double> desired_q_;
  std::vector<double> current_q_;
  std::vector<double> prev_q_;
  std::vector<double> estimated_dq_;
  std::optional<rclcpp::Time> last_feedback_stamp_;
  std::optional<rclcpp::Time> last_desired_stamp_;
};
}  // namespace fr5_sdk_execution

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  try
  {
    auto node = std::make_shared<fr5_sdk_execution::Fr5ServoJExecutorNode>();
    rclcpp::spin(node);
  }
  catch (const std::exception& e)
  {
    auto logger = rclcpp::get_logger("fr5_servoj_executor_node");
    RCLCPP_ERROR(logger, "Failed to start FR5 ServoJ executor node: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
