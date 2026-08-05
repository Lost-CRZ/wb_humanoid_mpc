#pragma once

#include <cstddef>
#include <string>
#include <unordered_map>
#include <vector>

#include "common.h"
#include "ulh_low_level_controller/PDControllerTpl.hpp"

namespace ulh_low_level_controller
{

using G1PDJointConfig = PDJointConfig;

class G1PDController
{
public:
  using Controller = PDControllerTpl<double>;
  using JointConfig = G1PDJointConfig;

  explicit G1PDController(const std::vector<JointConfig> & joint_configs);

  double compute(
    const std::string & joint_name,
    double desired_position,
    double current_position,
    double desired_velocity,
    double current_velocity) const;

  double computeFromDefault(
    const std::string & joint_name,
    double current_position,
    double current_velocity) const;

private:
  std::size_t indexOf(const std::string & joint_name) const;

  std::vector<double> default_angles_;
  std::vector<Controller> controllers_;
  std::unordered_map<std::string, std::size_t> joint_index_by_name_;
};

}  // namespace ulh_low_level_controller
