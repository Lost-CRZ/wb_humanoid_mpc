#pragma once

#include <string>

#include <rclcpp/rclcpp.hpp>

#include "placo_leg_ik/placo_leg_ik_config.hpp"

namespace placo_leg_ik
{

class PlacoLegIkConfigLoader
{
public:
  explicit PlacoLegIkConfigLoader(rclcpp::Node & node);

  PlacoLegIkNodeParams load();

private:
  double declareNumericParameter(const std::string & name);
  double declareNumericParameter(const std::string & name, double default_value);
  void validate(const PlacoLegIkNodeParams & params) const;

  rclcpp::Node & node_;
};

}  // namespace placo_leg_ik
