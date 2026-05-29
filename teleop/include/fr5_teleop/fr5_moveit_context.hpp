#pragma once

#include <Eigen/Geometry>

#include <memory>
#include <string>
#include <vector>

#include <moveit/robot_model/robot_model.hpp>
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <rclcpp/rclcpp.hpp>

namespace fr5_teleop
{
class Fr5MoveitContext
{
public:
  explicit Fr5MoveitContext(const rclcpp::Node::SharedPtr& node);

  bool solve_pose_ik(
      const std::vector<double>& seed_q,
      const Eigen::Isometry3d& target_pose,
      std::vector<double>& solution_q,
      double timeout_sec) const;

  bool compute_current_pose(
      const std::vector<double>& current_q,
      Eigen::Isometry3d& pose) const;

  std::size_t dof() const;
  const std::string& ee_link() const;
  const std::string& group_name() const;
  const std::vector<std::string>& joint_names() const;

private:
  std::string read_text_file(const std::string& path) const;

  template <typename T>
  void declare_or_set_parameter(const std::string& name, const T& value)
  {
    if (!node_->has_parameter(name))
    {
      node_->declare_parameter<T>(name, value);
    }
    else
    {
      node_->set_parameter(rclcpp::Parameter(name, value));
    }
  }

  void configure_robot_description_parameters();

  rclcpp::Node::SharedPtr node_;
  std::string group_name_;
  std::string ee_link_;
  std::string urdf_path_;
  std::string srdf_path_;
  std::vector<std::string> joint_names_;
  robot_model_loader::RobotModelLoaderPtr loader_;
  moveit::core::RobotModelPtr model_;
  const moveit::core::JointModelGroup* joint_model_group_{nullptr};
};
}  // namespace fr5_teleop
