#include <algorithm>
#include <array>
#include <chrono>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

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

namespace fr5_trajectory_planner
{
class Fr5QuinticTrajectoryNode : public rclcpp::Node
{
public:
  Fr5QuinticTrajectoryNode()
  : rclcpp::Node(
        "fr5_quintic_trajectory_node",
        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))
  {
    dof_ = get_or_declare_parameter<int>(*this, "dof", 6);
    if (dof_ <= 0)
    {
      throw std::runtime_error("dof must be positive.");
    }

    target_ik_topic_ =
        get_or_declare_parameter<std::string>(*this, "target_ik_topic", "target_ik_q");
    desired_topic_ = get_or_declare_parameter<std::string>(*this, "desired_topic", "desired_q");
    current_q_topic_ = get_or_declare_parameter<std::string>(*this, "current_q_topic", "current_q");
    current_dq_topic_ = get_or_declare_parameter<std::string>(*this, "current_dq_topic", "current_dq");
    publish_period_ = get_or_declare_parameter<double>(*this, "publish_period", 0.01);
    trajectory_duration_ = get_or_declare_parameter<double>(*this, "trajectory_duration", 0.2);
    target_timeout_ = get_or_declare_parameter<double>(*this, "target_timeout", 0.12);
    retarget_interval_ = get_or_declare_parameter<double>(*this, "retarget_interval", 0.05);

    auto default_home = std::vector<double>(kDefaultHomeQ.begin(), kDefaultHomeQ.end());
    home_q_ = get_or_declare_vector_parameter(*this, "home_q", default_home);
    validate_joint_size(home_q_, "home_q");

    desired_q_ = home_q_;
    current_q_ = desired_q_;
    current_dq_.assign(static_cast<std::size_t>(dof_), 0.0);
    start_q_ = current_q_;
    start_dq_ = current_dq_;
    goal_q_ = current_q_;
    goal_dq_.assign(static_cast<std::size_t>(dof_), 0.0);

    target_ik_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        target_ik_topic_,
        10,
        std::bind(&Fr5QuinticTrajectoryNode::target_ik_callback, this, std::placeholders::_1));
    current_q_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        current_q_topic_,
        10,
        std::bind(&Fr5QuinticTrajectoryNode::current_q_callback, this, std::placeholders::_1));
    current_dq_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        current_dq_topic_,
        10,
        std::bind(&Fr5QuinticTrajectoryNode::current_dq_callback, this, std::placeholders::_1));
    desired_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(desired_topic_, 10);

    timer_ = create_wall_timer(
        std::chrono::duration<double>(publish_period_),
        std::bind(&Fr5QuinticTrajectoryNode::publish_desired_q, this));

    publish_message(desired_q_);
    last_published_q_ = desired_q_;
    idle_hold_published_ = true;

    RCLCPP_INFO(
        get_logger(),
        "FR5 quintic trajectory node ready. target_ik_topic=%s current_q_topic=%s current_dq_topic=%s desired_topic=%s publish_period=%.4f trajectory_duration=%.4f target_timeout=%.4f",
        target_ik_topic_.c_str(),
        current_q_topic_.c_str(),
        current_dq_topic_.c_str(),
        desired_topic_.c_str(),
        publish_period_,
        trajectory_duration_,
        target_timeout_);
  }

private:
  void validate_joint_size(const std::vector<double>& values, const std::string& name) const
  {
    if (values.size() != static_cast<std::size_t>(dof_))
    {
      throw std::runtime_error(name + " must contain exactly " + std::to_string(dof_) + " elements.");
    }
  }

  void current_q_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
  {
    validate_joint_size(msg->data, "current_q message");
    current_q_ = msg->data;
  }

  void current_dq_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
  {
    validate_joint_size(msg->data, "current_dq message");
    current_dq_ = msg->data;
  }

  void target_ik_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
  {
    validate_joint_size(msg->data, "target_ik_q message");
    const auto now_time = now();
    const bool should_restart =
        !trajectory_active_ ||
        !trajectory_start_time_ ||
        !last_retarget_time_ ||
        (now_time - *last_retarget_time_).seconds() >= retarget_interval_;

    if (should_restart)
    {
      start_q_ = current_q_;
      start_dq_ = current_dq_;
      goal_q_ = msg->data;
      goal_dq_.assign(static_cast<std::size_t>(dof_), 0.0);
      trajectory_start_time_ = now_time;
      last_retarget_time_ = now_time;
      trajectory_active_ = true;
      idle_hold_published_ = false;
    }
    else
    {
      goal_q_ = msg->data;
      goal_dq_.assign(static_cast<std::size_t>(dof_), 0.0);
    }

    last_target_time_ = now_time;
  }

  void cancel_trajectory_and_hold()
  {
    trajectory_active_ = false;
    trajectory_start_time_.reset();
    desired_q_ = current_q_;
    publish_if_changed(desired_q_);
    idle_hold_published_ = true;
  }

  void publish_desired_q()
  {
    if (last_target_time_ &&
        (now() - *last_target_time_).seconds() > target_timeout_)
    {
      cancel_trajectory_and_hold();
      last_target_time_.reset();
      return;
    }

    if (trajectory_active_ && trajectory_start_time_)
    {
      const double elapsed = (now() - *trajectory_start_time_).seconds();
      const double T = std::max(trajectory_duration_, 1e-6);
      const double t = std::clamp(elapsed, 0.0, T);

      desired_q_.resize(static_cast<std::size_t>(dof_));
      for (std::size_t i = 0; i < desired_q_.size(); ++i)
      {
        desired_q_[i] = evaluate_quintic(
            start_q_[i],
            start_dq_[i],
            0.0,
            goal_q_[i],
            goal_dq_[i],
            0.0,
            T,
            t);
      }

      if (elapsed >= T)
      {
        desired_q_ = goal_q_;
        trajectory_active_ = false;
        idle_hold_published_ = false;
      }

      publish_if_changed(desired_q_);
    }
    else
    {
      if (!idle_hold_published_)
      {
        desired_q_ = current_q_;
        publish_if_changed(desired_q_);
        idle_hold_published_ = true;
      }
    }
  }

  void publish_message(const std::vector<double>& q)
  {
    std_msgs::msg::Float64MultiArray msg;
    msg.data = q;
    desired_pub_->publish(msg);
  }

  void publish_if_changed(const std::vector<double>& q)
  {
    if (last_published_q_ && q.size() == last_published_q_->size())
    {
      bool unchanged = true;
      for (std::size_t i = 0; i < q.size(); ++i)
      {
        if (std::abs(q[i] - (*last_published_q_)[i]) > 1e-9)
        {
          unchanged = false;
          break;
        }
      }
      if (unchanged)
      {
        return;
      }
    }

    publish_message(q);
    last_published_q_ = q;
  }

  double evaluate_quintic(
      double q0,
      double dq0,
      double ddq0,
      double qT,
      double dqT,
      double ddqT,
      double T,
      double t) const
  {
    const double a0 = q0;
    const double a1 = dq0;
    const double a2 = ddq0 / 2.0;

    const double T2 = T * T;
    const double T3 = T2 * T;
    const double T4 = T3 * T;
    const double T5 = T4 * T;

    const double c0 = qT - (a0 + a1 * T + a2 * T2);
    const double c1 = dqT - (a1 + 2.0 * a2 * T);
    const double c2 = ddqT - (2.0 * a2);

    const double a3 = (10.0 * c0 - 4.0 * c1 * T + 0.5 * c2 * T2) / T3;
    const double a4 = (-15.0 * c0 + 7.0 * c1 * T - c2 * T2) / T4;
    const double a5 = (6.0 * c0 - 3.0 * c1 * T + 0.5 * c2 * T2) / T5;

    const double t2 = t * t;
    const double t3 = t2 * t;
    const double t4 = t3 * t;
    const double t5 = t4 * t;
    return a0 + a1 * t + a2 * t2 + a3 * t3 + a4 * t4 + a5 * t5;
  }

  int dof_{6};
  std::string target_ik_topic_;
  std::string desired_topic_;
  std::string current_q_topic_;
  std::string current_dq_topic_;
  double publish_period_{0.01};
  double trajectory_duration_{0.2};
  double target_timeout_{0.12};
  double retarget_interval_{0.05};

  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr target_ik_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr current_q_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr current_dq_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr desired_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::vector<double> home_q_;
  std::vector<double> start_q_;
  std::vector<double> start_dq_;
  std::vector<double> goal_q_;
  std::vector<double> goal_dq_;
  std::vector<double> desired_q_;
  std::vector<double> current_q_;
  std::vector<double> current_dq_;
  std::optional<std::vector<double>> last_published_q_;
  std::optional<rclcpp::Time> trajectory_start_time_;
  std::optional<rclcpp::Time> last_target_time_;
  std::optional<rclcpp::Time> last_retarget_time_;
  bool trajectory_active_{false};
  bool idle_hold_published_{false};
};
}  // namespace fr5_trajectory_planner

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  try
  {
    auto node = std::make_shared<fr5_trajectory_planner::Fr5QuinticTrajectoryNode>();
    rclcpp::spin(node);
  }
  catch (const std::exception& e)
  {
    auto logger = rclcpp::get_logger("fr5_quintic_trajectory_node");
    RCLCPP_ERROR(logger, "Failed to start quintic trajectory node: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
