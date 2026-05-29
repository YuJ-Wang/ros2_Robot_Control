#pragma once

#include <cstddef>
#include <vector>

namespace fr5_sim_controller
{
class JointPidController
{
public:
  explicit JointPidController(std::size_t dof);

  void set_gains(
      const std::vector<double>& kp,
      const std::vector<double>& ki,
      const std::vector<double>& kd);

  void set_integral_limits(const std::vector<double>& limits);
  void set_output_limits(const std::vector<double>& limits);
  void reset();

  // This controller is intended to be interpreted as a joint-torque controller.
  // If kp/ki/kd are tuned with torque units, the returned vector should be read as
  // tau = [tau1, ..., tauN].
  std::vector<double> compute(
      const std::vector<double>& target_q,
      const std::vector<double>& current_q,
      const std::vector<double>& current_dq,
      double dt);

private:
  void validate_size(const std::vector<double>& values, const char* name) const;

  std::size_t dof_;
  std::vector<double> kp_;
  std::vector<double> ki_;
  std::vector<double> kd_;
  std::vector<double> integral_;
  std::vector<double> integral_limits_;
  std::vector<double> output_limits_;
};
}  // namespace fr5_sim_controller
