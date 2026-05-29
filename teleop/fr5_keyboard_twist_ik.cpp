#include "fr5_sim_controller/fr5_moveit_context.hpp"

#include <Eigen/Core>

#include <cstdio>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <sys/select.h>
#include <termios.h>
#include <unistd.h>
#include <vector>

#include <rclcpp/rclcpp.hpp>

namespace
{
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

void print_help()
{
  std::cout
      << "FR5 keyboard twist IK controls\n"
      << "  w / s : +x / -x linear acceleration\n"
      << "  a / d : +y / -y linear acceleration\n"
      << "  q / e : +z / -z linear acceleration\n"
      << "  i / k : +rx / -rx angular acceleration\n"
      << "  j / l : +ry / -ry angular acceleration\n"
      << "  u / o : +rz / -rz angular acceleration\n"
      << "  stop sending key repeats for key_timeout seconds => accel=0, twist=0\n"
      << "  r     : reset current_q to initial configuration\n"
      << "  h     : print this help\n"
      << "  x     : exit\n";
}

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
}  // namespace

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
      "fr5_keyboard_twist_ik",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

  try
  {
    fr5_sim_controller::Fr5MoveitContext context(node);

    const std::vector<double> default_q = {0.0, -1.57, 1.57, 0.0, 1.57, 0.0};
    const auto initial_q = get_or_declare_parameter<std::vector<double>>(node, "current_q", default_q);
    auto current_q = initial_q;
    const double linear_acceleration = get_or_declare_parameter<double>(node, "linear_acceleration", 0.05);
    const double angular_acceleration = get_or_declare_parameter<double>(node, "angular_acceleration", 1.0);
    const double dt = get_or_declare_parameter<double>(node, "dt", 0.1);
    const double damping_lambda = get_or_declare_parameter<double>(node, "damping_lambda", 0.05);
    const double key_timeout = get_or_declare_parameter<double>(node, "key_timeout", 0.12);

    if (current_q.size() != context.dof())
    {
      throw std::runtime_error("current_q size does not match FR5 degrees of freedom.");
    }

    print_help();
    TerminalRawMode raw_mode;
    Eigen::Matrix<double, 6, 1> current_twist = Eigen::Matrix<double, 6, 1>::Zero();

    while (rclcpp::ok())
    {
      int ch = 0;
      const bool has_key = read_key_with_timeout(key_timeout, ch);

      if (!has_key)
      {
        current_twist.setZero();
        continue;
      }

      if (ch == 'x')
      {
        break;
      }

      if (ch == 'h')
      {
        print_help();
        continue;
      }

      if (ch == 'r')
      {
        current_q = initial_q;
        current_twist.setZero();
        std::cout << "current_q reset.\n";
        continue;
      }

      Eigen::Matrix<double, 6, 1> acceleration = Eigen::Matrix<double, 6, 1>::Zero();
      switch (ch)
      {
        case 'w': acceleration(0) = linear_acceleration; break;
        case 's': acceleration(0) = -linear_acceleration; break;
        case 'a': acceleration(1) = linear_acceleration; break;
        case 'd': acceleration(1) = -linear_acceleration; break;
        case 'q': acceleration(2) = linear_acceleration; break;
        case 'e': acceleration(2) = -linear_acceleration; break;
        case 'i': acceleration(3) = angular_acceleration; break;
        case 'k': acceleration(3) = -angular_acceleration; break;
        case 'j': acceleration(4) = angular_acceleration; break;
        case 'l': acceleration(4) = -angular_acceleration; break;
        case 'u': acceleration(5) = angular_acceleration; break;
        case 'o': acceleration(5) = -angular_acceleration; break;
        default:
          continue;
      }

      current_twist += acceleration * dt;

      std::vector<double> joint_velocity;
      if (!context.compute_twist_to_joint_velocity(current_q, current_twist, joint_velocity, damping_lambda))
      {
        RCLCPP_ERROR(node->get_logger(), "Failed to compute joint velocity from keyboard twist.");
        continue;
      }

      for (std::size_t i = 0; i < current_q.size(); ++i)
      {
        current_q[i] += joint_velocity[i] * dt;
      }

      std::cout << "acceleration:";
      for (int i = 0; i < 6; ++i)
      {
        std::cout << ' ' << acceleration(i);
      }
      std::cout << "\ntwist:";
      for (int i = 0; i < 6; ++i)
      {
        std::cout << ' ' << current_twist(i);
      }
      std::cout << "\njoint_velocity:";
      for (double value : joint_velocity)
      {
        std::cout << ' ' << value;
      }
      std::cout << "\ncurrent_q:";
      for (double value : current_q)
      {
        std::cout << ' ' << value;
      }
      std::cout << "\n\n";
    }
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(node->get_logger(), "fr5_keyboard_twist_ik failed: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
