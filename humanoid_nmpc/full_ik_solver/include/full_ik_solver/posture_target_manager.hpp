#pragma once

#include <string>

#include <Eigen/Geometry>

#include "full_ik_solver/common.hpp"

namespace full_ik_solver
{

class PostureTargetManager
{
public:
  explicit PostureTargetManager(const PostureTargetConfig & config);

  LegTargetSet update(
    const Eigen::Affine3d & initial_base_world,
    const Eigen::Affine3d & initial_left_foot_world,
    const Eigen::Affine3d & initial_right_foot_world,
    const PicoPostureButtons & buttons,
    double time);

  void accept(const LegTargetSet & targets);
  const LegTargetSet & acceptedTargets() const;

private:
  void initialize(
    const Eigen::Affine3d & base_world,
    const Eigen::Affine3d & left_foot_world,
    const Eigen::Affine3d & right_foot_world);
  bool debounced(double time) const;
  bool applyButtons(
    const PicoPostureButtons & buttons,
    double time,
    double & spacing,
    double & height,
    std::string & status);
  Eigen::Vector3d lateralAxis(const Eigen::Affine3d & base_world) const;
  double signedSpacing(
    const Eigen::Affine3d & base_world,
    const Eigen::Affine3d & left_foot_world,
    const Eigen::Affine3d & right_foot_world) const;

  PostureTargetConfig config_;
  LegTargetSet accepted_;
  double accepted_spacing_ = 0.0;
  double last_button_time_ = -1.0;
  PicoPostureButtons previous_buttons_;
  bool initialized_ = false;
};

}  // namespace full_ik_solver
