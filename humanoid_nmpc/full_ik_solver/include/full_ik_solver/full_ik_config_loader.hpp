#pragma once

#include <string>

#include <rclcpp/rclcpp.hpp>

#include "full_ik_solver/common.hpp"

namespace full_ik_solver
{

class FullIkConfigLoader
{
public:
  explicit FullIkConfigLoader(rclcpp::Node & node);

  FullIkConfig load();

private:
  double declareNumericParameter(const std::string & name, double default_value);
  void validate(const FullIkConfig & config) const;

  rclcpp::Node & node_;
};

}  // namespace full_ik_solver
