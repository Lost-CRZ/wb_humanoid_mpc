#pragma once

#include <string>

#include <Eigen/Geometry>

#include "full_ik_solver/common.hpp"

namespace full_ik_solver
{

// PostureTargetManager owns accepted pelvis/stance-foot targets for button posture control.
//
// Input:
// - Initial base/foot poses, Pico button events, and command time.
//
// Output:
// - LegTargetSet candidate or accepted target set with command flags and status.
//
// Main public API:
// - update() proposes the next target set.
// - accept() commits a validated target set.
// - acceptedTargets() exposes the last committed target set.
//
// Target/core function:
// - applyButtons() converts debounced A/B/X/Y commands into spacing/height deltas.
class PostureTargetManager
{
public:
  explicit PostureTargetManager(const PostureTargetConfig & config);

  LegTargetSet update(
    const Eigen::Affine3d & initial_base_world,
    const FootPoseSet & initial_foot_world,
    const PicoPostureButtons & buttons,
    double time);

  void accept(const LegTargetSet & targets);
  const LegTargetSet & acceptedTargets() const;

private:
  void initialize(
    const Eigen::Affine3d & base_world,
    const FootPoseSet & foot_world);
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
    const FootPoseSet & foot_world) const;

  PostureTargetConfig config_;
  LegTargetSet accepted_;
  double accepted_spacing_ = 0.0;
  double last_button_time_ = -1.0;
  PicoPostureButtons previous_buttons_;
  bool initialized_ = false;
};

}  // namespace full_ik_solver
