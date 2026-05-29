#include "fr5_sim_controller/joint_pid_controller.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <vector>

#include <rclcpp/rclcpp.hpp>

namespace
{
std::vector<double> read_vector_parameter(
    const rclcpp::Node::SharedPtr& node,
    const std::string& name,
    const std::vector<double>& default_value)
{
  if (node->has_parameter(name))
  {
    return node->get_parameter(name).get_value<std::vector<double>>();
  }
  return node->declare_parameter<std::vector<double>>(name, default_value);
}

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

void validate_size(
    const std::vector<double>& values,
    std::size_t expected_size,
    const std::string& name)
{
  if (values.size() != expected_size)
  {
    throw std::runtime_error(name + " must contain exactly " + std::to_string(expected_size) + " elements.");
  }
}
}  // namespace

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
      "fr5_joint_pid_demo",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

  try
  {
    constexpr std::size_t kDof = 6;
    const std::vector<double> default_q = {0.0, -1.57, 1.57, 0.0, 1.57, 0.0};
    const std::vector<double> default_kp = {80.0, 80.0, 60.0, 20.0, 15.0, 10.0};
    const std::vector<double> default_ki = {2.0, 2.0, 1.5, 0.5, 0.3, 0.2};
    const std::vector<double> default_kd = {20.0, 20.0, 15.0, 5.0, 4.0, 3.0};
    const std::vector<double> default_integral_limits = {0.5, 0.5, 0.5, 0.3, 0.3, 0.3};
    const std::vector<double> default_output_limits = {150.0, 150.0, 150.0, 30.0, 30.0, 30.0};
    const std::vector<double> default_inertia = {6.0, 6.0, 5.0, 2.0, 1.5, 1.0};
    const std::vector<double> default_viscous_damping = {8.0, 8.0, 6.0, 2.0, 1.5, 1.0};

    const auto current_q = read_vector_parameter(node, "current_q", default_q);
    const auto current_dq = read_vector_parameter(node, "current_dq", std::vector<double>(kDof, 0.0));
    const auto target_q = read_vector_parameter(
        node,
        "target_q",
        std::vector<double>{0.3, -1.2, 1.0, 0.2, 1.2, -0.1});
    const auto kp = read_vector_parameter(node, "kp", default_kp);
    const auto ki = read_vector_parameter(node, "ki", default_ki);
    const auto kd = read_vector_parameter(node, "kd", default_kd);
    const auto integral_limits = read_vector_parameter(node, "integral_limits", default_integral_limits);
    const auto output_limits = read_vector_parameter(node, "output_limits", default_output_limits);
    const auto inertia = read_vector_parameter(node, "inertia", default_inertia);
    const auto viscous_damping = read_vector_parameter(node, "viscous_damping", default_viscous_damping);
    const double dt = get_or_declare_parameter<double>(node, "dt", 0.002);
    const int steps = get_or_declare_parameter<int>(node, "steps", 4000);
    const int print_every = get_or_declare_parameter<int>(node, "print_every", 400);

    validate_size(current_q, kDof, "current_q");
    validate_size(current_dq, kDof, "current_dq");
    validate_size(target_q, kDof, "target_q");
    validate_size(kp, kDof, "kp");
    validate_size(ki, kDof, "ki");
    validate_size(kd, kDof, "kd");
    validate_size(integral_limits, kDof, "integral_limits");
    validate_size(output_limits, kDof, "output_limits");
    validate_size(inertia, kDof, "inertia");
    validate_size(viscous_damping, kDof, "viscous_damping");

    if (dt <= 0.0)
    {
      throw std::runtime_error("dt must be positive.");
    }
    if (steps <= 0)
    {
      throw std::runtime_error("steps must be positive.");
    }

    fr5_sim_controller::JointPidController controller(kDof);
    controller.set_gains(kp, ki, kd);
    controller.set_integral_limits(integral_limits);
    controller.set_output_limits(output_limits);

    std::vector<double> q = current_q;
    std::vector<double> dq = current_dq;
    std::vector<double> command(kDof, 0.0);

    for (int step = 0; step < steps; ++step)
    {
      command = controller.compute(target_q, q, dq, dt);
      for (std::size_t i = 0; i < kDof; ++i)
      {
        const double ddq = (command[i] - viscous_damping[i] * dq[i]) / inertia[i];
        dq[i] += ddq * dt;
        q[i] += dq[i] * dt;
      }

      if (print_every > 0 && (step % print_every == 0 || step == steps - 1))
      {
        double max_error = 0.0;
        for (std::size_t i = 0; i < kDof; ++i)
        {
          max_error = std::max(max_error, std::abs(target_q[i] - q[i]));
        }

        std::ostringstream message;
        message << "step=" << step << " max_error=" << std::fixed << std::setprecision(6) << max_error;
        RCLCPP_INFO(node->get_logger(), "%s", message.str().c_str());
      }
    }

    std::cout << "final_q:";
    for (double value : q)
    {
      std::cout << ' ' << value;
    }
    std::cout << '\n';

    std::cout << "final_dq:";
    for (double value : dq)
    {
      std::cout << ' ' << value;
    }
    std::cout << '\n';

    std::cout << "control_command:";
    for (double value : command)
    {
      std::cout << ' ' << value;
    }
    std::cout << '\n';
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(node->get_logger(), "fr5_joint_pid_demo failed: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
