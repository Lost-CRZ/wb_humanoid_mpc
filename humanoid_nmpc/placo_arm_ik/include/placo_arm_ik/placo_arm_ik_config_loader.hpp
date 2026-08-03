#pragma once

#include <string>

#include <rclcpp/rclcpp.hpp>

#include "placo_arm_ik/placo_arm_ik_config.hpp"

namespace placo_arm_ik
{

class PlacoArmIkConfigLoader
{
public:
  explicit PlacoArmIkConfigLoader(rclcpp::Node & node);

  PlacoArmIkNodeParams load();

private:
  double declareNumericParameter(const std::string & name);
  double declareNumericParameter(const std::string & name, double default_value);
  void validate(const PlacoArmIkNodeParams & params) const;

  rclcpp::Node & node_;
};

}  // namespace placo_arm_ik
