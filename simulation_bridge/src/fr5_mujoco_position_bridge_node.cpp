#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace fs = std::filesystem;

namespace
{
constexpr std::array<const char*, 6> kJointNames = {"j1", "j2", "j3", "j4", "j5", "j6"};
constexpr std::array<double, 6> kHomeQpos = {
    0.0,
    -M_PI / 2.0,
    M_PI / 2.0,
    0.0,
    M_PI / 2.0,
    0.0,
};
constexpr std::array<double, 6> kDefaultLowerLimits = {
    -3.0543, -4.6251, -2.8274, -4.6251, -3.0543, -3.0543};
constexpr std::array<double, 6> kDefaultUpperLimits = {
    3.0543, 1.4835, 2.8274, 1.4835, 3.0543, 3.0543};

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

fs::path resolve_model_path(const fs::path& candidate)
{
  if (candidate.is_absolute() && fs::exists(candidate))
  {
    return candidate;
  }

  const fs::path cwd_candidate = fs::current_path() / candidate;
  if (fs::exists(cwd_candidate))
  {
    return fs::canonical(cwd_candidate);
  }

  fs::path probe = fs::current_path();
  while (!probe.empty())
  {
    const fs::path nested = probe / candidate;
    if (fs::exists(nested))
    {
      return fs::canonical(nested);
    }
    if (probe == probe.root_path())
    {
      break;
    }
    probe = probe.parent_path();
  }

  throw std::runtime_error("Could not resolve MuJoCo model path: " + candidate.string());
}
}  // namespace

namespace fr5_simulation_bridge
{
class Fr5MujocoPositionBridgeNode : public rclcpp::Node
{
public:
  Fr5MujocoPositionBridgeNode()
  : rclcpp::Node("fr5_mujoco_position_bridge_node")
  {
    model_path_ = get_or_declare_parameter<std::string>(
        *this, "model_path", "FR5_SIM/simulation/models/fr5.xml");
    desired_topic_ = get_or_declare_parameter<std::string>(*this, "desired_topic", "desired_q");
    current_q_topic_ =
        get_or_declare_parameter<std::string>(*this, "current_q_topic", "current_q");
    current_dq_topic_ =
        get_or_declare_parameter<std::string>(*this, "current_dq_topic", "current_dq");
    control_period_ = get_or_declare_parameter<double>(*this, "control_period", 0.008);
    command_timeout_ = get_or_declare_parameter<double>(*this, "command_timeout", 0.2);
    publish_home_once_ = get_or_declare_parameter<bool>(*this, "publish_home_once", true);
    lower_limits_ = get_or_declare_vector_parameter(
        *this,
        "lower_limits",
        std::vector<double>(kDefaultLowerLimits.begin(), kDefaultLowerLimits.end()));
    upper_limits_ = get_or_declare_vector_parameter(
        *this,
        "upper_limits",
        std::vector<double>(kDefaultUpperLimits.begin(), kDefaultUpperLimits.end()));
    validate_size(lower_limits_, "lower_limits");
    validate_size(upper_limits_, "upper_limits");

    load_model();
    initialize_joint_indices();
    reset_to_home();

    desired_q_.assign(kHomeQpos.begin(), kHomeQpos.end());

    desired_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        desired_topic_,
        10,
        std::bind(&Fr5MujocoPositionBridgeNode::desired_callback, this, std::placeholders::_1));
    current_q_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(current_q_topic_, 10);
    current_dq_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(current_dq_topic_, 10);

    if (publish_home_once_)
    {
      publish_state();
    }

    timer_ = create_wall_timer(
        std::chrono::duration<double>(control_period_),
        std::bind(&Fr5MujocoPositionBridgeNode::step_simulation, this));

    RCLCPP_INFO(
        get_logger(),
        "FR5 MuJoCo position bridge ready. model=%s desired_topic=%s current_q_topic=%s current_dq_topic=%s dt=%.4f direct_position_mode=true",
        resolved_model_path_.c_str(),
        desired_topic_.c_str(),
        current_q_topic_.c_str(),
        current_dq_topic_.c_str(),
        model_->opt.timestep);
  }

  ~Fr5MujocoPositionBridgeNode() override
  {
    if (data_)
    {
      mj_deleteData(data_);
      data_ = nullptr;
    }
    if (model_)
    {
      mj_deleteModel(model_);
      model_ = nullptr;
    }
  }

private:
  void validate_size(const std::vector<double>& values, const std::string& name) const
  {
    if (values.size() != kJointNames.size())
    {
      throw std::runtime_error(name + " must contain exactly 6 elements.");
    }
  }

  void load_model()
  {
    const fs::path resolved = resolve_model_path(fs::path(model_path_));
    resolved_model_path_ = resolved.string();

    char error[1024] = {0};
    model_ = mj_loadXML(resolved_model_path_.c_str(), nullptr, error, sizeof(error));
    if (!model_)
    {
      throw std::runtime_error(std::string("Failed to load MuJoCo model: ") + error);
    }

    data_ = mj_makeData(model_);
    if (!data_)
    {
      throw std::runtime_error("Failed to create MuJoCo data.");
    }
  }

  void initialize_joint_indices()
  {
    for (std::size_t i = 0; i < kJointNames.size(); ++i)
    {
      const int joint_id = mj_name2id(model_, mjOBJ_JOINT, kJointNames[i]);
      if (joint_id < 0)
      {
        throw std::runtime_error(std::string("Could not find joint in MuJoCo model: ") + kJointNames[i]);
      }

      qpos_ids_[i] = model_->jnt_qposadr[joint_id];
      dof_ids_[i] = model_->jnt_dofadr[joint_id];
    }
  }

  void reset_to_home()
  {
    mj_resetData(model_, data_);
    for (std::size_t i = 0; i < kJointNames.size(); ++i)
    {
      data_->qpos[qpos_ids_[i]] = kHomeQpos[i];
      data_->qvel[dof_ids_[i]] = 0.0;
    }
    mj_forward(model_, data_);
  }

  void desired_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
  {
    validate_size(msg->data, "desired_q message");
    desired_q_ = msg->data;
    last_desired_time_ = this->now();
    RCLCPP_INFO_THROTTLE(
        get_logger(),
        *get_clock(),
        500,
        "Received desired_q: [%.4f, %.4f, %.4f, %.4f, %.4f, %.4f]",
        desired_q_[0],
        desired_q_[1],
        desired_q_[2],
        desired_q_[3],
        desired_q_[4],
        desired_q_[5]);
  }

  void apply_direct_position_command()
  {
    double max_abs_delta = 0.0;
    for (std::size_t i = 0; i < desired_q_.size(); ++i)
    {
      const double current_q = data_->qpos[qpos_ids_[i]];
      max_abs_delta = std::max(max_abs_delta, std::abs(desired_q_[i] - current_q));
      data_->qpos[qpos_ids_[i]] =
          std::clamp(desired_q_[i], lower_limits_[i], upper_limits_[i]);
      data_->qvel[dof_ids_[i]] = 0.0;
    }
    mj_forward(model_, data_);
    RCLCPP_INFO_THROTTLE(
        get_logger(),
        *get_clock(),
        500,
        "Applied desired_q to MuJoCo. max_abs_joint_delta=%.6f",
        max_abs_delta);
  }

  void step_simulation()
  {
    const bool has_recent_desired =
        last_desired_time_ &&
        (this->now() - *last_desired_time_).seconds() <= command_timeout_;
    if (!has_recent_desired)
    {
      freeze_robot();
      publish_state();
      return;
    }

    apply_direct_position_command();
    publish_state();
  }

  std::vector<double> get_current_q() const
  {
    std::vector<double> q(kJointNames.size(), 0.0);
    for (std::size_t i = 0; i < kJointNames.size(); ++i)
    {
      q[i] = data_->qpos[qpos_ids_[i]];
    }
    return q;
  }

  void freeze_robot()
  {
    for (std::size_t i = 0; i < kJointNames.size(); ++i)
    {
      data_->qvel[dof_ids_[i]] = 0.0;
    }
    mj_forward(model_, data_);
  }

  void publish_state()
  {
    std_msgs::msg::Float64MultiArray q_msg;
    std_msgs::msg::Float64MultiArray dq_msg;
    q_msg.data.resize(kJointNames.size());
    dq_msg.data.resize(kJointNames.size());

    for (std::size_t i = 0; i < kJointNames.size(); ++i)
    {
      q_msg.data[i] = data_->qpos[qpos_ids_[i]];
      dq_msg.data[i] = data_->qvel[dof_ids_[i]];
    }

    current_q_pub_->publish(q_msg);
    current_dq_pub_->publish(dq_msg);
  }

  std::string model_path_;
  std::string resolved_model_path_;
  std::string desired_topic_;
  std::string current_q_topic_;
  std::string current_dq_topic_;
  double control_period_{0.008};
  double command_timeout_{0.2};
  bool publish_home_once_{true};

  mjModel* model_{nullptr};
  mjData* data_{nullptr};
  std::array<int, 6> qpos_ids_{};
  std::array<int, 6> dof_ids_{};

  std::vector<double> lower_limits_;
  std::vector<double> upper_limits_;
  std::vector<double> desired_q_;
  std::optional<rclcpp::Time> last_desired_time_;

  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr desired_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr current_q_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr current_dq_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace fr5_simulation_bridge

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  try
  {
    auto node = std::make_shared<fr5_simulation_bridge::Fr5MujocoPositionBridgeNode>();
    rclcpp::spin(node);
  }
  catch (const std::exception& e)
  {
    auto logger = rclcpp::get_logger("fr5_mujoco_position_bridge_node");
    RCLCPP_ERROR(logger, "Failed to start FR5 MuJoCo position bridge: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
