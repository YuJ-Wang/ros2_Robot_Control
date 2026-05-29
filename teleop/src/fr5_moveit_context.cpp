#include "fr5_teleop/fr5_moveit_context.hpp"

#include <fstream>
#include <sstream>
#include <stdexcept>

namespace fr5_teleop
{
namespace
{
constexpr const char* kDefaultUrdfPath = "/home/machine-vision/Robotik/Model/fairino5_v6.urdf";
constexpr const char* kDefaultSrdfPath =
    "/home/machine-vision/Robotik/frcobot_ros2/fairino5_v6_moveit2_config/config/fairino5_v6_robot.srdf";

template <typename T>
T get_or_declare_parameter(
    const rclcpp::Node::SharedPtr& node,
    const std::string& name,
    const T& default_value)
{
  if (node->has_parameter(name))
  {
    return node->get_parameter(name).get_value<T>();
  }
  return node->declare_parameter<T>(name, default_value);
}
}  // namespace

Fr5MoveitContext::Fr5MoveitContext(const rclcpp::Node::SharedPtr& node)
: node_(node)
{
  group_name_ = get_or_declare_parameter<std::string>(node_, "group_name", "fairino5_v6_group");
  ee_link_ = get_or_declare_parameter<std::string>(node_, "ee_link", "wrist3_link");
  urdf_path_ = get_or_declare_parameter<std::string>(node_, "urdf_path", kDefaultUrdfPath);
  srdf_path_ = get_or_declare_parameter<std::string>(node_, "srdf_path", kDefaultSrdfPath);
  joint_names_ = get_or_declare_parameter<std::vector<std::string>>(
      node_,
      "joint_names",
      std::vector<std::string>{"j1", "j2", "j3", "j4", "j5", "j6"});

  configure_robot_description_parameters();

  loader_ = std::make_shared<robot_model_loader::RobotModelLoader>(node_, "robot_description");
  model_ = loader_->getModel();
  if (!model_)
  {
    throw std::runtime_error("Failed to load MoveIt robot model for FR5.");
  }

  joint_model_group_ = model_->getJointModelGroup(group_name_);
  if (!joint_model_group_)
  {
    throw std::runtime_error("Failed to find joint model group: " + group_name_);
  }
}

std::string Fr5MoveitContext::read_text_file(const std::string& path) const
{
  std::ifstream file(path);
  if (!file.is_open())
  {
    throw std::runtime_error("Failed to open file: " + path);
  }
  std::ostringstream buffer;
  buffer << file.rdbuf();
  return buffer.str();
}

void Fr5MoveitContext::configure_robot_description_parameters()
{
  declare_or_set_parameter("robot_description", read_text_file(urdf_path_));
  declare_or_set_parameter("robot_description_semantic", read_text_file(srdf_path_));
  declare_or_set_parameter(
      "robot_description_kinematics." + group_name_ + ".kinematics_solver",
      std::string("kdl_kinematics_plugin/KDLKinematicsPlugin"));
  declare_or_set_parameter(
      "robot_description_kinematics." + group_name_ + ".kinematics_solver_search_resolution",
      0.005);
  declare_or_set_parameter(
      "robot_description_kinematics." + group_name_ + ".kinematics_solver_timeout",
      0.05);
}

bool Fr5MoveitContext::compute_current_pose(
    const std::vector<double>& current_q,
    Eigen::Isometry3d& pose) const
{
  if (current_q.size() != joint_model_group_->getVariableCount())
  {
    return false;
  }

  moveit::core::RobotState state(model_);
  state.setToDefaultValues();
  state.setJointGroupPositions(joint_model_group_, current_q);
  state.update();
  pose = state.getGlobalLinkTransform(ee_link_);
  return true;
}

bool Fr5MoveitContext::solve_pose_ik(
    const std::vector<double>& seed_q,
    const Eigen::Isometry3d& target_pose,
    std::vector<double>& solution_q,
    double timeout_sec) const
{
  if (seed_q.size() != joint_model_group_->getVariableCount())
  {
    return false;
  }

  moveit::core::RobotState state(model_);
  state.setToDefaultValues();
  state.setJointGroupPositions(joint_model_group_, seed_q);
  state.update();

  const bool ok = state.setFromIK(joint_model_group_, target_pose, ee_link_, timeout_sec);
  if (!ok)
  {
    return false;
  }

  state.copyJointGroupPositions(joint_model_group_, solution_q);
  return true;
}

std::size_t Fr5MoveitContext::dof() const
{
  return joint_model_group_->getVariableCount();
}

const std::string& Fr5MoveitContext::ee_link() const
{
  return ee_link_;
}

const std::string& Fr5MoveitContext::group_name() const
{
  return group_name_;
}

const std::vector<std::string>& Fr5MoveitContext::joint_names() const
{
  return joint_names_;
}
}  // namespace fr5_teleop
