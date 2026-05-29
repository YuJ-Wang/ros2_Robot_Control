#include "fr5_kinematics/fr5_moveit_context.hpp"

#include <Eigen/Geometry>

#include <array>
#include <stdexcept>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace
{
constexpr std::array<double, 6> kDefaultHomeQ = {
    0.0,
    -1.5707963267948966,
    1.5707963267948966,
    0.0,
    1.5707963267948966,
    0.0,
};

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

namespace fr5_kinematics
{
class Fr5PoseIkNode : public rclcpp::Node
{
public:
  Fr5PoseIkNode()
  : rclcpp::Node(
        "fr5_pose_ik_node",
        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)),
    shared_this_alias_(std::shared_ptr<rclcpp::Node>(this, [](rclcpp::Node*) {})),
    context_(shared_this_alias_)
  {
    target_topic_ = get_or_declare_parameter<std::string>(*this, "target_topic", "target_q");
    desired_topic_ = get_or_declare_parameter<std::string>(*this, "desired_topic", "target_ik_q");
    current_q_topic_ = get_or_declare_parameter<std::string>(*this, "current_q_topic", "current_q");
    ik_timeout_ = get_or_declare_parameter<double>(*this, "ik_timeout", 0.05);
    position_only_ik_ = get_or_declare_parameter<bool>(*this, "position_only_ik", true);

    auto default_home = std::vector<double>(kDefaultHomeQ.begin(), kDefaultHomeQ.end());
    current_q_ = get_or_declare_vector_parameter(*this, "home_q", default_home);
    validate_joint_size(current_q_, "home_q");
    desired_q_ = current_q_;

    target_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        target_topic_,
        10,
        std::bind(&Fr5PoseIkNode::target_callback, this, std::placeholders::_1));
    current_q_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        current_q_topic_,
        10,
        std::bind(&Fr5PoseIkNode::current_q_callback, this, std::placeholders::_1));
    desired_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(desired_topic_, 10);

    publish_message(desired_q_);

    RCLCPP_INFO(
        get_logger(),
        "FR5 pose IK node ready. target_topic=%s current_q_topic=%s target_ik_q_topic=%s ik_timeout=%.4f position_only_ik=%s",
        target_topic_.c_str(),
        current_q_topic_.c_str(),
        desired_topic_.c_str(),
        ik_timeout_,
        position_only_ik_ ? "true" : "false");
  }

private:
  void validate_joint_size(const std::vector<double>& values, const std::string& name) const
  {
    if (values.size() != context_.dof())
    {
      throw std::runtime_error(name + " must contain exactly " + std::to_string(context_.dof()) + " elements.");
    }
  }

  Eigen::Isometry3d pose_from_msg(const geometry_msgs::msg::PoseStamped& msg) const
  {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation().x() = msg.pose.position.x;
    pose.translation().y() = msg.pose.position.y;
    pose.translation().z() = msg.pose.position.z;
    Eigen::Quaterniond q(
        msg.pose.orientation.w,
        msg.pose.orientation.x,
        msg.pose.orientation.y,
        msg.pose.orientation.z);
    q.normalize();
    pose.linear() = q.toRotationMatrix();
    return pose;
  }

  void current_q_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
  {
    validate_joint_size(msg->data, "current_q message");
    current_q_ = msg->data;
  }

  void target_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    std::vector<double> solved_q;
    const Eigen::Isometry3d target_pose = pose_from_msg(*msg);
    const bool ok = position_only_ik_
                        ? context_.solve_position_ik(
                              current_q_,
                              target_pose.translation(),
                              solved_q,
                              ik_timeout_)
                        : context_.solve_pose_ik(current_q_, target_pose, solved_q, ik_timeout_);
    if (!ok)
    {
      RCLCPP_WARN(
          get_logger(),
          "MoveIt IK failed for target_q pose. position_only_ik=%s",
          position_only_ik_ ? "true" : "false");
      return;
    }

    desired_q_ = solved_q;
    publish_message(desired_q_);
  }

  void publish_message(const std::vector<double>& q)
  {
    std_msgs::msg::Float64MultiArray msg;
    msg.data = q;
    desired_pub_->publish(msg);
  }

  std::shared_ptr<rclcpp::Node> shared_this_alias_;
  Fr5MoveitContext context_;
  std::string target_topic_;
  std::string desired_topic_;
  std::string current_q_topic_;
  double ik_timeout_{0.05};
  bool position_only_ik_{true};

  std::vector<double> current_q_;
  std::vector<double> desired_q_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr target_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr current_q_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr desired_pub_;
};
}  // namespace fr5_kinematics

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  try
  {
    auto node = std::make_shared<fr5_kinematics::Fr5PoseIkNode>();
    rclcpp::spin(node);
  }
  catch (const std::exception& e)
  {
    auto logger = rclcpp::get_logger("fr5_pose_ik_node");
    RCLCPP_ERROR(logger, "Failed to start pose IK node: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
