#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <chrono>
#include <fstream>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit/robot_model/robot_model.hpp>
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace
{
constexpr const char* kDefaultUrdfPath =
    "/home/machine-vision/Robotik/FR5_SIM/simulation/models/fairino5_v6.urdf";
constexpr const char* kDefaultSrdfPath =
    "/home/machine-vision/Robotik/frcobot_ros2/fairino5_v6_moveit2_config/config/fairino5_v6_robot.srdf";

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

namespace fr5_constraints
{
class Fr5RcmCameraToTargetNode : public rclcpp::Node
{
public:
  Fr5RcmCameraToTargetNode()
  : rclcpp::Node(
        "fr5_rcm_camera_to_target_node",
        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)),
    shared_this_alias_(std::shared_ptr<rclcpp::Node>(this, [](rclcpp::Node*) {}))
  {
    camera_topic_ = get_or_declare_parameter<std::string>(*this, "camera_topic", "camera_q");
    current_q_topic_ = get_or_declare_parameter<std::string>(*this, "current_q_topic", "current_q");
    target_topic_ = get_or_declare_parameter<std::string>(*this, "target_topic", "target_q");
    group_name_ = get_or_declare_parameter<std::string>(*this, "group_name", "fairino5_v6_group");
    ee_link_ = get_or_declare_parameter<std::string>(*this, "ee_link", "wrist3_link");
    shaft_link_ = get_or_declare_parameter<std::string>(*this, "shaft_link", "wrist3_link");
    urdf_path_ = get_or_declare_parameter<std::string>(*this, "urdf_path", kDefaultUrdfPath);
    srdf_path_ = get_or_declare_parameter<std::string>(*this, "srdf_path", kDefaultSrdfPath);
    integration_dt_ = get_or_declare_parameter<double>(*this, "integration_dt", 0.01);
    finite_difference_step_ = get_or_declare_parameter<double>(*this, "finite_difference_step", 1e-5);
    task_gain_ = get_or_declare_parameter<double>(*this, "task_gain", 4.0);
    rcm_gain_ = get_or_declare_parameter<double>(*this, "rcm_gain", 12.0);
    damping_ = get_or_declare_parameter<double>(*this, "damping", 1e-3);
    max_joint_step_ = get_or_declare_parameter<double>(*this, "max_joint_step", 0.05);
    shaft_axis_local_ = get_or_declare_vector_parameter(*this, "shaft_axis_local", {0.0, 0.0, 1.0});
    shaft_point_offset_ = get_or_declare_vector_parameter(*this, "shaft_point_offset", {0.0, 0.0, 0.0});
    rcm_point_ = get_or_declare_vector_parameter(*this, "rcm_point", {0.0, 0.0, 0.2});
    use_local_rcm_point_ = get_or_declare_parameter<bool>(*this, "use_local_rcm_point", false);
    rcm_point_offset_local_ = get_or_declare_vector_parameter(*this, "rcm_point_offset_local", {0.0, 0.0, 0.17});
    initialize_absolute_rcm_point_from_current_state_ =
        get_or_declare_parameter<bool>(*this, "initialize_absolute_rcm_point_from_current_state", true);
    camera_to_end_effector_translation_mm_ =
        get_or_declare_vector_parameter(*this, "camera_to_end_effector_translation_mm", {0.0, 0.0, 0.0});

    if (
        shaft_axis_local_.size() != 3 ||
        shaft_point_offset_.size() != 3 ||
        rcm_point_.size() != 3 ||
        rcm_point_offset_local_.size() != 3 ||
        camera_to_end_effector_translation_mm_.size() != 3)
    {
      throw std::runtime_error(
          "shaft_axis_local, shaft_point_offset, rcm_point, rcm_point_offset_local, and camera_to_end_effector_translation_mm must each contain 3 values.");
    }

    configure_robot_description_parameters();
    loader_ = std::make_shared<robot_model_loader::RobotModelLoader>(shared_this_alias_, "robot_description");
    model_ = loader_->getModel();
    if (!model_)
    {
      throw std::runtime_error("Failed to load MoveIt robot model for FR5 RCM camera-to-target node.");
    }

    joint_model_group_ = model_->getJointModelGroup(group_name_);
    if (!joint_model_group_)
    {
      throw std::runtime_error("Failed to find joint model group: " + group_name_);
    }

    if (!model_->hasLinkModel(ee_link_))
    {
      throw std::runtime_error("Failed to find ee_link in MoveIt robot model: " + ee_link_);
    }

    if (!model_->hasLinkModel(shaft_link_))
    {
      RCLCPP_WARN(
          get_logger(),
          "shaft_link '%s' is not present in the MoveIt robot model. Falling back to ee_link '%s'.",
          shaft_link_.c_str(),
          ee_link_.c_str());
      shaft_link_ = ee_link_;
    }

    current_q_.assign(joint_model_group_->getVariableCount(), 0.0);

    camera_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        camera_topic_,
        10,
        std::bind(&Fr5RcmCameraToTargetNode::camera_callback, this, std::placeholders::_1));
    current_q_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        current_q_topic_,
        10,
        std::bind(&Fr5RcmCameraToTargetNode::current_q_callback, this, std::placeholders::_1));
    target_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(target_topic_, 10);

    RCLCPP_INFO(
        get_logger(),
        "FR5 RCM camera-to-target node ready. camera_topic=%s current_q_topic=%s target_topic=%s ee_link=%s shaft_link=%s",
        camera_topic_.c_str(),
        current_q_topic_.c_str(),
        target_topic_.c_str(),
        ee_link_.c_str(),
        shaft_link_.c_str());
  }

private:
  void configure_robot_description_parameters()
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
        true);
  }

  template <typename T>
  void declare_or_set_parameter(const std::string& name, const T& value)
  {
    if (!this->has_parameter(name))
    {
      this->declare_parameter<T>(name, value);
    }
    else
    {
      this->set_parameter(rclcpp::Parameter(name, value));
    }
  }

  std::string read_text_file(const std::string& path) const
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

  Eigen::Vector3d to_vec3(const std::vector<double>& values) const
  {
    return Eigen::Vector3d(values[0], values[1], values[2]);
  }

  Eigen::Vector3d camera_offset_m() const
  {
    return Eigen::Vector3d(
        camera_to_end_effector_translation_mm_[0] * 1e-3,
        camera_to_end_effector_translation_mm_[1] * 1e-3,
        camera_to_end_effector_translation_mm_[2] * 1e-3);
  }

  Eigen::Vector3d compute_rcm_error(
      const Eigen::Vector3d& shaft_point,
      const Eigen::Vector3d& shaft_dir,
      const Eigen::Vector3d& rcm_point) const
  {
    const Eigen::Vector3d u = shaft_dir.normalized();
    return (Eigen::Matrix3d::Identity() - u * u.transpose()) * (rcm_point - shaft_point);
  }

  void current_q_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
  {
    if (msg->data.size() != joint_model_group_->getVariableCount())
    {
      RCLCPP_WARN(get_logger(), "Received current_q with wrong dimension: %zu", msg->data.size());
      return;
    }
    current_q_ = msg->data;
  }

  void camera_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    desired_camera_position_ = Eigen::Vector3d(
        msg->pose.position.x,
        msg->pose.position.y,
        msg->pose.position.z);
    publish_target_pose_from_current_state();
  }

  bool compute_kinematics(
      const std::vector<double>& q,
      Eigen::Isometry3d& T_ee,
      Eigen::Vector3d& camera_origin,
      Eigen::Vector3d& shaft_point,
      Eigen::Vector3d& shaft_dir) const
  {
    moveit::core::RobotState state(model_);
    state.setToDefaultValues();
    state.setJointGroupPositions(joint_model_group_, q);
    state.update();

    T_ee = state.getGlobalLinkTransform(ee_link_);
    const Eigen::Isometry3d T_shaft = state.getGlobalLinkTransform(shaft_link_);

    camera_origin = T_ee.translation() + T_ee.linear() * camera_offset_m();
    shaft_point = T_shaft.translation() + T_shaft.linear() * to_vec3(shaft_point_offset_);
    shaft_dir = T_shaft.linear() * to_vec3(shaft_axis_local_);
    return shaft_dir.norm() > 1e-12;
  }

  Eigen::Vector3d resolve_rcm_point(
      const std::vector<double>& q,
      const Eigen::Vector3d& shaft_point)
  {
    if (use_local_rcm_point_)
    {
      moveit::core::RobotState state(model_);
      state.setToDefaultValues();
      state.setJointGroupPositions(joint_model_group_, q);
      state.update();

      const Eigen::Isometry3d T_shaft = state.getGlobalLinkTransform(shaft_link_);
      return shaft_point + T_shaft.linear() * to_vec3(rcm_point_offset_local_);
    }

    if (absolute_rcm_point_base_)
    {
      return *absolute_rcm_point_base_;
    }

    if (initialize_absolute_rcm_point_from_current_state_)
    {
      moveit::core::RobotState state(model_);
      state.setToDefaultValues();
      state.setJointGroupPositions(joint_model_group_, q);
      state.update();

      const Eigen::Isometry3d T_shaft = state.getGlobalLinkTransform(shaft_link_);
      absolute_rcm_point_base_ = shaft_point + T_shaft.linear() * to_vec3(rcm_point_offset_local_);
      RCLCPP_INFO(
          get_logger(),
          "Initialized absolute RCM point at base coordinates [%.4f, %.4f, %.4f]",
          absolute_rcm_point_base_->x(),
          absolute_rcm_point_base_->y(),
          absolute_rcm_point_base_->z());
      return *absolute_rcm_point_base_;
    }

    return to_vec3(rcm_point_);
  }

  void compute_numerical_jacobians(
      const std::vector<double>& q,
      const Eigen::Vector3d& camera_origin,
      const Eigen::Vector3d& shaft_point,
      const Eigen::Vector3d& shaft_dir,
      const Eigen::Vector3d& rcm_point,
      Eigen::MatrixXd& J_task,
      Eigen::MatrixXd& J_rcm) const
  {
    const Eigen::Vector3d e_rcm_nominal = compute_rcm_error(shaft_point, shaft_dir, rcm_point);

    for (std::size_t i = 0; i < q.size(); ++i)
    {
      std::vector<double> q_perturbed = q;
      q_perturbed[i] += finite_difference_step_;

      Eigen::Isometry3d T_ee_perturbed = Eigen::Isometry3d::Identity();
      Eigen::Vector3d camera_origin_perturbed;
      Eigen::Vector3d shaft_point_perturbed;
      Eigen::Vector3d shaft_dir_perturbed;
      if (!compute_kinematics(q_perturbed, T_ee_perturbed, camera_origin_perturbed, shaft_point_perturbed, shaft_dir_perturbed))
      {
        J_task.col(static_cast<Eigen::Index>(i)).setZero();
        J_rcm.col(static_cast<Eigen::Index>(i)).setZero();
        continue;
      }

      J_task.col(static_cast<Eigen::Index>(i)) =
          (camera_origin_perturbed - camera_origin) / finite_difference_step_;

      const Eigen::Vector3d e_rcm_perturbed =
          compute_rcm_error(shaft_point_perturbed, shaft_dir_perturbed, rcm_point);
      J_rcm.col(static_cast<Eigen::Index>(i)) =
          (e_rcm_perturbed - e_rcm_nominal) / finite_difference_step_;
    }
  }

  void publish_target_pose_from_current_state()
  {
    if (!desired_camera_position_)
    {
      return;
    }

    const std::size_t dof = joint_model_group_->getVariableCount();
    if (current_q_.size() != dof)
    {
      return;
    }

    Eigen::Isometry3d T_ee = Eigen::Isometry3d::Identity();
    Eigen::Vector3d camera_origin;
    Eigen::Vector3d shaft_point;
    Eigen::Vector3d shaft_dir;
    if (!compute_kinematics(current_q_, T_ee, camera_origin, shaft_point, shaft_dir))
    {
      return;
    }

    const Eigen::Vector3d rcm_point = resolve_rcm_point(current_q_, shaft_point);
    const Eigen::Vector3d e_task = *desired_camera_position_ - camera_origin;
    const Eigen::Vector3d e_rcm = compute_rcm_error(shaft_point, shaft_dir, rcm_point);

    Eigen::MatrixXd J_task(3, static_cast<Eigen::Index>(dof));
    Eigen::MatrixXd J_rcm(3, static_cast<Eigen::Index>(dof));
    compute_numerical_jacobians(current_q_, camera_origin, shaft_point, shaft_dir, rcm_point, J_task, J_rcm);

    Eigen::MatrixXd A(6, static_cast<Eigen::Index>(dof));
    A.topRows(3) = J_task;
    A.bottomRows(3) = J_rcm;

    Eigen::VectorXd b(6);
    b.head(3) = task_gain_ * e_task;
    b.tail(3) = -rcm_gain_ * e_rcm;

    const Eigen::MatrixXd H =
        A.transpose() * A +
        (damping_ * damping_) * Eigen::MatrixXd::Identity(static_cast<Eigen::Index>(dof), static_cast<Eigen::Index>(dof));
    const Eigen::VectorXd g = A.transpose() * b;
    const Eigen::VectorXd qdot = H.ldlt().solve(g);

    std::vector<double> q_next = current_q_;
    for (std::size_t i = 0; i < dof; ++i)
    {
      const double dq = std::clamp(qdot[static_cast<Eigen::Index>(i)] * integration_dt_, -max_joint_step_, max_joint_step_);
      q_next[i] += dq;
    }

    moveit::core::RobotState state(model_);
    state.setToDefaultValues();
    state.setJointGroupPositions(joint_model_group_, q_next);
    state.update();
    const Eigen::Isometry3d target_pose = state.getGlobalLinkTransform(ee_link_);

    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp = now();
    msg.header.frame_id = "base_link";
    msg.pose.position.x = target_pose.translation().x();
    msg.pose.position.y = target_pose.translation().y();
    msg.pose.position.z = target_pose.translation().z();
    const Eigen::Quaterniond q(target_pose.rotation());
    msg.pose.orientation.x = q.x();
    msg.pose.orientation.y = q.y();
    msg.pose.orientation.z = q.z();
    msg.pose.orientation.w = q.w();
    target_pub_->publish(msg);
  }

  std::shared_ptr<rclcpp::Node> shared_this_alias_;
  std::string camera_topic_;
  std::string current_q_topic_;
  std::string target_topic_;
  std::string group_name_;
  std::string ee_link_;
  std::string shaft_link_;
  std::string urdf_path_;
  std::string srdf_path_;
  double integration_dt_{0.01};
  double finite_difference_step_{1e-5};
  double task_gain_{4.0};
  double rcm_gain_{12.0};
  double damping_{1e-3};
  double max_joint_step_{0.05};
  std::vector<double> shaft_axis_local_;
  std::vector<double> shaft_point_offset_;
  std::vector<double> rcm_point_;
  bool use_local_rcm_point_{false};
  std::vector<double> rcm_point_offset_local_;
  bool initialize_absolute_rcm_point_from_current_state_{true};
  std::vector<double> camera_to_end_effector_translation_mm_;
  std::optional<Eigen::Vector3d> absolute_rcm_point_base_;

  robot_model_loader::RobotModelLoaderPtr loader_;
  moveit::core::RobotModelPtr model_;
  const moveit::core::JointModelGroup* joint_model_group_{nullptr};

  std::vector<double> current_q_;
  std::optional<Eigen::Vector3d> desired_camera_position_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr camera_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr current_q_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pub_;
};
}  // namespace fr5_constraints

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  try
  {
    auto node = std::make_shared<fr5_constraints::Fr5RcmCameraToTargetNode>();
    rclcpp::spin(node);
  }
  catch (const std::exception& e)
  {
    auto logger = rclcpp::get_logger("fr5_rcm_camera_to_target_node");
    RCLCPP_ERROR(logger, "Failed to start FR5 RCM camera-to-target node: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
