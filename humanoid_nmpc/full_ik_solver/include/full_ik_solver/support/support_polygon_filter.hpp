#pragma once

#include <optional>
#include <vector>

#include <Eigen/Geometry>

#include "full_ik_solver/common.hpp"

namespace full_ik_solver
{

// SupportPolygonFilter owns CoM support checks and low-priority arm filtering.
//
// Input:
// - Referenced candidate, seed, and accepted JointState buffers.
// - LegTargetSet containing base and stance foot targets.
// - FullBodyKinematicsInterface for full G1 model updates and CoM reads.
//
// Output:
// - Candidate JointState may be modified in place if arm updates need scaling
//   or holding.
// - Accepted arm buffers and accepted_arms flag are updated only after support
//   validation succeeds.
//
// Main public API:
// - supportPolygon() builds the stance polygon from foot targets.
// - apply() runs the support layer for one solve pass.
//
// Target/core function:
// - Keep independent IK outputs lightweight by filtering only the lower-priority
//   arm update direction, without turning the solver into whole-body MPC/QP.
class SupportPolygonFilter
{
public:
  explicit SupportPolygonFilter(const FullIkConfig & config);

  std::vector<Eigen::Vector2d> supportPolygon(const FootPoseSet & foot_world) const;

  Eigen::Vector3d apply(
    const LegTargetSet & targets,
    const JointState & seed,
    JointState & selected,
    JointState & accepted_positions,
    bool & accepted_arms,
    std::vector<Eigen::Vector2d> & support_polygon,
    FullBodyKinematicsInterface & kinematics,
    SolverMonitor & monitor) const;

private:
  struct ArmFilterResult
  {
    SideArray<std::vector<double>> positions;
    double alpha = 0.0;

    std::vector<double> & arm(Side side)
    {
      return bySide(positions, side);
    }

    const std::vector<double> & arm(Side side) const
    {
      return bySide(positions, side);
    }
  };

  std::optional<ArmFilterResult> filterArmUpdateInsideSupport(
    const Eigen::Affine3d & base_world,
    const JointState & candidate,
    const JointState & accepted_positions,
    FullBodyKinematicsInterface & kinematics,
    const std::vector<Eigen::Vector2d> & support_polygon) const;

  const FullIkConfig & config_;
};

}  // namespace full_ik_solver
