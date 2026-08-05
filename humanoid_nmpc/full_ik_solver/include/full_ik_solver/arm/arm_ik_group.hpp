#pragma once

#include <memory>
#include <optional>
#include <string>

#include <Eigen/Geometry>

#include "full_ik_solver/arm/arm_ik_worker.hpp"
#include "full_ik_solver/common.hpp"

namespace full_ik_solver
{

// ArmIkGroup owns the left/right arm IK workers as one subsystem.
//
// Input:
// - World-frame hand/elbow targets from FullIkInput.
// - Current torso pose and per-side arm seeds.
//
// Output:
// - Latest internally accepted arm joint positions/velocities written into JointState.
// - Per-side worker status strings for the centralized solver monitor.
//
// Main public API:
// - start()/stop() manage both arm worker threads.
// - updateTargetsAndSample() updates worker targets and samples accepted arms.
//
// Target/core function:
// - Keep arm IK self-integration independent from the full-body support filter.
class ArmIkGroup
{
public:
  explicit ArmIkGroup(const FullIkConfig & config);
  ~ArmIkGroup();

  ArmIkGroup(const ArmIkGroup &) = delete;
  ArmIkGroup & operator=(const ArmIkGroup &) = delete;

  void start();
  void stop();
  SideArray<std::string> updateTargetsAndSample(
    const FullIkInput & input,
    const Eigen::Affine3d & torso_world,
    const std::optional<Eigen::Affine3d> & anchor_world,
    const JointState & seed,
    JointState & selected,
    JointState & velocities);

private:
  ArmIkWorker & worker(Side side);

  SideArray<std::unique_ptr<ArmIkWorker>> workers_;
};

}  // namespace full_ik_solver
