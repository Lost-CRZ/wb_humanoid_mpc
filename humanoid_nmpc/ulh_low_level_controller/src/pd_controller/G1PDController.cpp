#include "ulh_low_level_controller/G1PDController.hpp"

#include <stdexcept>

namespace ulh_low_level_controller
{

G1PDController::G1PDController(const std::vector<JointConfig> & joint_configs)
{
  if (joint_configs.empty()) {
    throw std::invalid_argument("G1PDController requires at least one joint config");
  }

  default_angles_.reserve(joint_configs.size());
  controllers_.reserve(joint_configs.size());

  for (const auto & config : joint_configs) {
    if (config.joint_name.empty()) {
      throw std::invalid_argument("G1PDController joint_name must not be empty");
    }
    if (joint_index_by_name_.find(config.joint_name) != joint_index_by_name_.end()) {
      throw std::invalid_argument("Duplicate G1 PD joint config: " + config.joint_name);
    }

    const auto index = controllers_.size();
    joint_index_by_name_.emplace(config.joint_name, index);
    default_angles_.push_back(config.default_angle);
    controllers_.emplace_back(config.kp, config.kd, config.effort_limit);
  }
}

double G1PDController::compute(
  const std::string & joint_name,
  const double desired_position,
  const double current_position,
  const double desired_velocity,
  const double current_velocity) const
{
  return controllers_.at(indexOf(joint_name)).compute(
    desired_position, current_position, desired_velocity, current_velocity);
}

double G1PDController::computeFromDefault(
  const std::string & joint_name,
  const double current_position,
  const double current_velocity) const
{
  const auto index = indexOf(joint_name);
  return controllers_.at(index).compute(default_angles_.at(index), current_position, 0.0, current_velocity);
}

std::size_t G1PDController::indexOf(const std::string & joint_name) const
{
  const auto joint = joint_index_by_name_.find(joint_name);
  if (joint == joint_index_by_name_.end()) {
    throw std::out_of_range("Unknown G1 PD joint: " + joint_name);
  }
  return joint->second;
}

}  // namespace ulh_low_level_controller
