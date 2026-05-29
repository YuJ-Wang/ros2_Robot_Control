#include "fr5_teleop/fr5_moveit_context.hpp"

#include <Eigen/Geometry>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <cstdio>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <array>
#include <chrono>
#include <sys/select.h>
#include <termios.h>
#include <unistd.h>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace
{
constexpr std::size_t kDirectionCount = 6;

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

class TerminalRawMode
{
public:
  TerminalRawMode()
  {
    if (tcgetattr(STDIN_FILENO, &original_) != 0)
    {
      throw std::runtime_error("Failed to read terminal attributes.");
    }

    termios raw = original_;
    raw.c_lflag &= static_cast<unsigned long>(~(ICANON | ECHO));
    raw.c_cc[VMIN] = 0;
    raw.c_cc[VTIME] = 0;

    if (tcsetattr(STDIN_FILENO, TCSANOW, &raw) != 0)
    {
      throw std::runtime_error("Failed to switch terminal to raw mode.");
    }
  }

  ~TerminalRawMode()
  {
    tcsetattr(STDIN_FILENO, TCSANOW, &original_);
  }

private:
  termios original_{};
};

bool read_key_with_timeout(double timeout_sec, int& key)
{
  fd_set readfds;
  FD_ZERO(&readfds);
  FD_SET(STDIN_FILENO, &readfds);

  timeval timeout{};
  timeout.tv_sec = static_cast<int>(timeout_sec);
  timeout.tv_usec = static_cast<int>((timeout_sec - static_cast<double>(timeout.tv_sec)) * 1e6);

  const int ready = select(STDIN_FILENO + 1, &readfds, nullptr, nullptr, &timeout);
  if (ready < 0)
  {
    throw std::runtime_error("select() failed while reading keyboard input.");
  }
  if (ready == 0)
  {
    return false;
  }

  unsigned char ch = 0;
  const ssize_t bytes = read(STDIN_FILENO, &ch, 1);
  if (bytes <= 0)
  {
    return false;
  }

  key = static_cast<int>(ch);
  return true;
}

void print_help()
{
  std::cout
      << "FR5 keyboard camera_q teleop (RCM front-end)\n"
      << "  w / s : +x / -x camera delta\n"
      << "  a / d : +y / -y camera delta\n"
      << "  q / e : +z / -z camera delta\n"
      << "  r     : republish current camera origin as camera_q\n"
      << "  h     : print this help\n"
      << "  x     : exit\n";
}
}  // namespace

namespace fr5_teleop
{
class Fr5KeyboardDesiredQNodeRcm : public rclcpp::Node
{
public:
  Fr5KeyboardDesiredQNodeRcm()
  : rclcpp::Node(
        "fr5_keyboard_desired_q_node_rcm",
        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)),
    shared_this_alias_(std::shared_ptr<rclcpp::Node>(this, [](rclcpp::Node*) {})),
    context_(shared_this_alias_)
  {
    camera_topic_ = get_or_declare_parameter<std::string>(shared_this_alias_, "camera_topic", "camera_q");
    current_topic_ = get_or_declare_parameter<std::string>(shared_this_alias_, "current_topic", "current_q");
    cartesian_speed_ = get_or_declare_parameter<double>(shared_this_alias_, "cartesian_speed", 1.0);
    command_period_ = get_or_declare_parameter<double>(shared_this_alias_, "command_period", 0.01);
    key_hold_timeout_ = get_or_declare_parameter<double>(shared_this_alias_, "key_hold_timeout", 0.12);
    camera_to_end_effector_translation_mm_ =
        get_or_declare_parameter<std::vector<double>>(
            shared_this_alias_,
            "camera_to_end_effector_translation_mm",
            std::vector<double>{0.0, 0.0, 0.0});
    if (camera_to_end_effector_translation_mm_.size() != 3)
    {
      throw std::runtime_error("camera_to_end_effector_translation_mm must contain 3 values.");
    }

    cartesian_step_ = cartesian_speed_ * command_period_;

    const std::vector<double> default_q = {0.0, -1.57, 1.57, 0.0, 1.57, 0.0};
    current_q_ = get_or_declare_parameter<std::vector<double>>(shared_this_alias_, "initial_q", default_q);
    if (current_q_.size() != context_.dof())
    {
      throw std::runtime_error("initial_q size does not match FR5 degrees of freedom.");
    }

    current_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        current_topic_,
        10,
        std::bind(&Fr5KeyboardDesiredQNodeRcm::current_callback, this, std::placeholders::_1));
    camera_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(camera_topic_, 10);

    RCLCPP_INFO(
        get_logger(),
        "FR5 keyboard RCM teleop ready. camera_topic=%s current_topic=%s cartesian_speed=%.4f m/s per_cycle_step=%.4f m command_period=%.3f s",
        camera_topic_.c_str(),
        current_topic_.c_str(),
        cartesian_speed_,
        cartesian_step_,
        command_period_);
  }

  void run()
  {
    print_help();
    TerminalRawMode raw_mode;
    using clock = std::chrono::steady_clock;
    const auto command_dt =
        std::chrono::duration_cast<clock::duration>(std::chrono::duration<double>(command_period_));
    auto next_tick = clock::now();

    while (rclcpp::ok())
    {
      rclcpp::spin_some(shared_this_alias_);

      int ch = 0;
      const bool has_key = read_key_with_timeout(command_period_, ch);
      if (has_key)
      {
        if (ch == 'x')
        {
          break;
        }

        if (ch == 'h')
        {
          print_help();
        }
        else if (ch == 'r')
        {
          publish_current_camera_target();
          std::cout << "Republished current camera origin as camera_q.\n";
        }
        else
        {
          update_key_state(ch, clock::now());
        }
      }

      const auto now = clock::now();
      if (now < next_tick)
      {
        continue;
      }
      next_tick = now + command_dt;

      refresh_key_states(now);

      const Eigen::Vector3d delta = compose_cartesian_delta();
      if (delta.isZero(0.0))
      {
        continue;
      }

      Eigen::Isometry3d current_pose = Eigen::Isometry3d::Identity();
      if (!context_.compute_current_pose(current_q_, current_pose))
      {
        RCLCPP_ERROR(get_logger(), "Failed to compute current pose from current_q.");
        continue;
      }

      const Eigen::Vector3d camera_origin = compute_camera_origin_in_base(current_pose);
      Eigen::Isometry3d camera_pose = current_pose;
      camera_pose.translation() = camera_origin + delta;

      publish_pose(camera_pose);
    }
  }

private:
  enum DirectionIndex : std::size_t
  {
    PlusX = 0,
    MinusX,
    PlusY,
    MinusY,
    PlusZ,
    MinusZ,
  };

  void current_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
  {
    if (msg->data.size() != context_.dof())
    {
      RCLCPP_WARN(get_logger(), "Received current_q with wrong dimension: %zu", msg->data.size());
      return;
    }
    current_q_ = msg->data;
  }

  Eigen::Vector3d compute_camera_origin_in_base(const Eigen::Isometry3d& current_pose) const
  {
    const Eigen::Vector3d camera_offset_m(
        camera_to_end_effector_translation_mm_[0] * 1e-3,
        camera_to_end_effector_translation_mm_[1] * 1e-3,
        camera_to_end_effector_translation_mm_[2] * 1e-3);
    return current_pose.translation() + current_pose.linear() * camera_offset_m;
  }

  void publish_current_camera_target()
  {
    Eigen::Isometry3d current_pose = Eigen::Isometry3d::Identity();
    if (!context_.compute_current_pose(current_q_, current_pose))
    {
      RCLCPP_ERROR(get_logger(), "Failed to compute current pose from current_q.");
      return;
    }

    Eigen::Isometry3d camera_pose = current_pose;
    camera_pose.translation() = compute_camera_origin_in_base(current_pose);
    publish_pose(camera_pose);
  }

  void publish_pose(const Eigen::Isometry3d& pose)
  {
    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp = now();
    msg.header.frame_id = "base_link";
    msg.pose.position.x = pose.translation().x();
    msg.pose.position.y = pose.translation().y();
    msg.pose.position.z = pose.translation().z();
    const Eigen::Quaterniond q(pose.rotation());
    msg.pose.orientation.x = q.x();
    msg.pose.orientation.y = q.y();
    msg.pose.orientation.z = q.z();
    msg.pose.orientation.w = q.w();
    camera_pub_->publish(msg);
  }

  void update_key_state(int ch, const std::chrono::steady_clock::time_point& now)
  {
    switch (ch)
    {
      case 'w':
        active_keys_[PlusX] = true;
        last_press_times_[PlusX] = now;
        break;
      case 's':
        active_keys_[MinusX] = true;
        last_press_times_[MinusX] = now;
        break;
      case 'a':
        active_keys_[PlusY] = true;
        last_press_times_[PlusY] = now;
        break;
      case 'd':
        active_keys_[MinusY] = true;
        last_press_times_[MinusY] = now;
        break;
      case 'q':
        active_keys_[PlusZ] = true;
        last_press_times_[PlusZ] = now;
        break;
      case 'e':
        active_keys_[MinusZ] = true;
        last_press_times_[MinusZ] = now;
        break;
      default:
        break;
    }
  }

  void refresh_key_states(const std::chrono::steady_clock::time_point& now)
  {
    const auto hold_timeout =
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(key_hold_timeout_));

    for (std::size_t i = 0; i < kDirectionCount; ++i)
    {
      if (active_keys_[i] && (now - last_press_times_[i]) > hold_timeout)
      {
        active_keys_[i] = false;
      }
    }
  }

  Eigen::Vector3d compose_cartesian_delta() const
  {
    Eigen::Vector3d delta = Eigen::Vector3d::Zero();
    if (active_keys_[PlusX]) delta.x() += cartesian_step_;
    if (active_keys_[MinusX]) delta.x() -= cartesian_step_;
    if (active_keys_[PlusY]) delta.y() += cartesian_step_;
    if (active_keys_[MinusY]) delta.y() -= cartesian_step_;
    if (active_keys_[PlusZ]) delta.z() += cartesian_step_;
    if (active_keys_[MinusZ]) delta.z() -= cartesian_step_;
    return delta;
  }

  std::shared_ptr<rclcpp::Node> shared_this_alias_;
  Fr5MoveitContext context_;
  std::string camera_topic_;
  std::string current_topic_;
  double cartesian_speed_{1.0};
  double cartesian_step_{0.01};
  double command_period_{0.01};
  double key_hold_timeout_{0.12};
  std::vector<double> current_q_;
  std::vector<double> camera_to_end_effector_translation_mm_;
  std::array<bool, kDirectionCount> active_keys_{{false, false, false, false, false, false}};
  std::array<std::chrono::steady_clock::time_point, kDirectionCount> last_press_times_{};

  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr current_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr camera_pub_;
};
}  // namespace fr5_teleop

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  try
  {
    auto node = std::make_shared<fr5_teleop::Fr5KeyboardDesiredQNodeRcm>();
    node->run();
  }
  catch (const std::exception& e)
  {
    auto logger = rclcpp::get_logger("fr5_keyboard_desired_q_node_rcm");
    RCLCPP_ERROR(logger, "fr5_keyboard_desired_q_node_rcm failed: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
