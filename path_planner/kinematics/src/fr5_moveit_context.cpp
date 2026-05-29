#include "fr5_kinematics/fr5_moveit_context.hpp"

#include <fstream>
#include <sstream>
#include <stdexcept>

namespace fr5_kinematics
{
namespace
{
constexpr const char* kDefaultUrdfPath =
    "/home/machine-vision/Robotik/FR5_SIM/simulation/models/fairino5_v6.urdf";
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
  position_only_ik_ = get_or_declare_parameter<bool>(node_, "position_only_ik", true);

  configure_robot_description_parameters();

  loader_ = std::make_shared<robot_model_loader::RobotModelLoader>(node_, "robot_description");
  model_ = loader_->getModel();
  if (!model_)
  {
    throw std::runtime_error("Failed to load MoveIt robot model for FR5 kinematics.");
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
  declare_or_set_parameter(
      "robot_description_kinematics." + group_name_ + ".position_only_ik",
      position_only_ik_);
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

bool Fr5MoveitContext::solve_position_ik(
    const std::vector<double>& seed_q,
    const Eigen::Vector3d& target_position,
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

  Eigen::Isometry3d seed_pose = state.getGlobalLinkTransform(ee_link_);
  seed_pose.translation() = target_position;

  const bool ok = state.setFromIK(joint_model_group_, seed_pose, ee_link_, timeout_sec);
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

const moveit::core::RobotModelPtr& Fr5MoveitContext::model() const
{
  return model_;
}

const moveit::core::JointModelGroup* Fr5MoveitContext::joint_model_group() const
{
  return joint_model_group_;
}

const std::string& Fr5MoveitContext::ee_link() const
{
  return ee_link_;
}

bool Fr5MoveitContext::has_link_model(const std::string& link_name) const
{
  return model_ && model_->hasLinkModel(link_name);
}
}  // namespace fr5_kinematics
