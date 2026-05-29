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
using namespace std::chrono_literals;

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
constexpr std::array<double, 6> kDefaultTorqueLimits = {150.0, 150.0, 150.0, 30.0, 30.0, 30.0};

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
class Fr5MujocoTorqueBridgeNode : public rclcpp::Node
{
public:
  Fr5MujocoTorqueBridgeNode()
  : rclcpp::Node("fr5_mujoco_torque_bridge_node")
  {
    model_path_ = get_or_declare_parameter<std::string>(
        *this, "model_path", "FR5_SIM/simulation/models/fr5.xml");
    torque_topic_ =
        get_or_declare_parameter<std::string>(*this, "torque_topic", "joint_torque_cmd");
    current_q_topic_ =
        get_or_declare_parameter<std::string>(*this, "current_q_topic", "current_q");
    current_dq_topic_ =
        get_or_declare_parameter<std::string>(*this, "current_dq_topic", "current_dq");
    control_period_ = get_or_declare_parameter<double>(*this, "control_period", 0.008);
    command_timeout_ = get_or_declare_parameter<double>(*this, "command_timeout", 0.05);
    add_bias_compensation_ =
        get_or_declare_parameter<bool>(*this, "add_bias_compensation", true);
    publish_home_once_ = get_or_declare_parameter<bool>(*this, "publish_home_once", true);

    auto torque_limits = get_or_declare_vector_parameter(
        *this,
        "torque_limits",
        std::vector<double>(kDefaultTorqueLimits.begin(), kDefaultTorqueLimits.end()));
    validate_size(torque_limits, "torque_limits");
    std::copy(torque_limits.begin(), torque_limits.end(), torque_limits_.begin());

    load_model();
    initialize_joint_indices();
    reset_to_home();

    torque_command_.fill(0.0);

    torque_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        torque_topic_,
        10,
        std::bind(&Fr5MujocoTorqueBridgeNode::torque_callback, this, std::placeholders::_1));
    current_q_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(current_q_topic_, 10);
    current_dq_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(current_dq_topic_, 10);

    if (publish_home_once_)
    {
      publish_state();
    }

    timer_ = create_wall_timer(
        std::chrono::duration<double>(control_period_),
        std::bind(&Fr5MujocoTorqueBridgeNode::step_simulation, this));

    RCLCPP_INFO(
        get_logger(),
        "FR5 MuJoCo torque bridge ready. model=%s torque_topic=%s current_q_topic=%s current_dq_topic=%s dt=%.4f add_bias_compensation=%s",
        resolved_model_path_.c_str(),
        torque_topic_.c_str(),
        current_q_topic_.c_str(),
        current_dq_topic_.c_str(),
        model_->opt.timestep,
        add_bias_compensation_ ? "true" : "false");
  }

  ~Fr5MujocoTorqueBridgeNode() override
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

  void torque_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
  {
    validate_size(msg->data, "joint_torque_cmd message");

    for (std::size_t i = 0; i < torque_command_.size(); ++i)
    {
      torque_command_[i] = std::clamp(msg->data[i], -torque_limits_[i], torque_limits_[i]);
    }
    last_command_time_ = this->now();
  }

  void step_simulation()
  {
    std::array<double, 6> applied_torque{};
    if (last_command_time_ &&
        (this->now() - *last_command_time_).seconds() <= command_timeout_)
    {
      applied_torque = torque_command_;
    }
    else
    {
      applied_torque.fill(0.0);
    }

    mj_rnePostConstraint(model_, data_);
    std::fill(data_->qfrc_applied, data_->qfrc_applied + model_->nv, 0.0);
    for (std::size_t i = 0; i < kJointNames.size(); ++i)
    {
      double tau = applied_torque[i];
      if (add_bias_compensation_)
      {
        tau += data_->qfrc_bias[dof_ids_[i]];
      }
      data_->qfrc_applied[dof_ids_[i]] = std::clamp(tau, -torque_limits_[i], torque_limits_[i]);
    }

    mj_step(model_, data_);
    publish_state();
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
  std::string torque_topic_;
  std::string current_q_topic_;
  std::string current_dq_topic_;
  double control_period_{0.008};
  double command_timeout_{0.05};
  bool add_bias_compensation_{true};
  bool publish_home_once_{true};

  mjModel* model_{nullptr};
  mjData* data_{nullptr};
  std::array<int, 6> qpos_ids_{};
  std::array<int, 6> dof_ids_{};
  std::array<double, 6> torque_limits_{kDefaultTorqueLimits};
  std::array<double, 6> torque_command_{};
  std::optional<rclcpp::Time> last_command_time_;

  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr torque_sub_;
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
    auto node = std::make_shared<fr5_simulation_bridge::Fr5MujocoTorqueBridgeNode>();
    rclcpp::spin(node);
  }
  catch (const std::exception& e)
  {
    auto logger = rclcpp::get_logger("fr5_mujoco_torque_bridge_node");
    RCLCPP_ERROR(logger, "Failed to start FR5 MuJoCo torque bridge: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
