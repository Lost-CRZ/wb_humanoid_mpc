#pragma once

#include <string>

#include <rclcpp/rclcpp.hpp>

#include "full_ik_solver/common.hpp"

namespace full_ik_solver
{

// FullIkConfigLoader owns ROS/YAML parameter loading for FullIkSolver.
//
// Input:
// - rclcpp::Node parameter interface and existing YAML parameter names.
//
// Output:
// - FullIkConfig with side-indexed arm/leg solver params, target frames, timing,
//   support filter settings, and candidate acceptance thresholds.
//
// Main public API:
// - load() declares parameters, fills config, validates it, and returns it.
//
// Target/core function:
// - validate() rejects invalid timing, vector-size, range, and threshold config.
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
