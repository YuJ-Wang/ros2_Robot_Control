#include "fr5_sim_controller/joint_pid_controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace fr5_sim_controller
{
JointPidController::JointPidController(std::size_t dof)
: dof_(dof),
  kp_(dof, 0.0),
  ki_(dof, 0.0),
  kd_(dof, 0.0),
  integral_(dof, 0.0),
  integral_limits_(dof, 1e9),
  output_limits_(dof, 1e9)
{
}

void JointPidController::validate_size(const std::vector<double>& values, const char* name) const
{
  if (values.size() != dof_)
  {
    throw std::invalid_argument(std::string(name) + " size does not match controller dof");
  }
}

void JointPidController::set_gains(
    const std::vector<double>& kp,
    const std::vector<double>& ki,
    const std::vector<double>& kd)
{
  validate_size(kp, "kp");
  validate_size(ki, "ki");
  validate_size(kd, "kd");
  kp_ = kp;
  ki_ = ki;
  kd_ = kd;
}

void JointPidController::set_integral_limits(const std::vector<double>& limits)
{
  validate_size(limits, "integral_limits");
  integral_limits_ = limits;
}

void JointPidController::set_output_limits(const std::vector<double>& limits)
{
  validate_size(limits, "output_limits");
  output_limits_ = limits;
}

void JointPidController::reset()
{
  std::fill(integral_.begin(), integral_.end(), 0.0);
}

std::vector<double> JointPidController::compute(
    const std::vector<double>& target_q,
    const std::vector<double>& current_q,
    const std::vector<double>& current_dq,
    double dt)
{
  validate_size(target_q, "target_q");
  validate_size(current_q, "current_q");
  validate_size(current_dq, "current_dq");
  if (dt <= 0.0)
  {
    throw std::invalid_argument("dt must be positive");
  }

  std::vector<double> output(dof_, 0.0);
  for (std::size_t i = 0; i < dof_; ++i)
  {
    const double error = target_q[i] - current_q[i];
    integral_[i] += error * dt;
    integral_[i] = std::clamp(integral_[i], -integral_limits_[i], integral_limits_[i]);

    const double command =
        kp_[i] * error +
        ki_[i] * integral_[i] -
        kd_[i] * current_dq[i];

    output[i] = std::clamp(command, -output_limits_[i], output_limits_[i]);
  }
  return output;
}
}  // namespace fr5_sim_controller
