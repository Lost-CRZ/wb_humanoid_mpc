#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <placo_leg_ik/placo_leg_ik_solver.hpp>

#include "full_ik_solver/common.hpp"
#include "full_ik_solver/posture/posture_target_manager.hpp"

namespace full_ik_solver
{

class SupportPolygonFilter;

// LegPostureSolver owns posture target generation and left/right leg IK.
//
// Input:
// - Pico posture buttons through FullIkInput.
// - Referenced seed, selected, and accepted JointState buffers.
// - FullBodyKinematicsInterface for full-model candidate checks.
// - SupportPolygonFilter for CoM support polygon construction.
//
// Output:
// - LegTargetSet candidate/accepted target for the current solve pass.
// - selected.leg(side), accepted_positions.leg(side), and internal posture
//   acceptance state are updated only after candidate checks pass.
//
// Main public API:
// - initializeAcceptedTargets() seeds stance contact targets once.
// - postureTargets() creates the current posture candidate from input buttons.
// - solve() runs the leg layer and commits/rejects posture state.
//
// Target/core function:
// - Keep lower-body posture IK independent from arm IK and support filtering
//   while preserving fixed stance z and flat-foot contact constraints.
class LegPostureSolver
{
public:
  explicit LegPostureSolver(const FullIkConfig & config);

  void initializeAcceptedTargets(
    const Eigen::Affine3d & base_world,
    const FootPoseSet & foot_world,
    double time);
  LegTargetSet postureTargets(const FullIkInput & input);
  void solve(
    LegTargetSet & targets,
    const JointState & seed,
    JointState & selected,
    JointState & accepted_positions,
    FullBodyKinematicsInterface & kinematics,
    const SupportPolygonFilter & support_filter,
    SolverMonitor & monitor);

private:
  struct LimbIkResult
  {
    std::vector<double> positions;
    Eigen::Affine3d seed_ee_pose = Eigen::Affine3d::Identity();
    Eigen::Affine3d candidate_ee_pose = Eigen::Affine3d::Identity();
    Eigen::Affine3d target_pose = Eigen::Affine3d::Identity();
    std::optional<std::string> failure_reason;
    bool has_target = true;
  };

  enum class LegBranchMode
  {
    // Normal posture spacing mode: base is the solver root, foot is the target.
    FootTarget,

    // Height mode: stance contact is anchored, pelvis/base frame is the target.
    UpperTarget,
  };

  struct LegBranchSolvers
  {
    placo_leg_ik::PlacoLegIkSolverParams upper_params;
    std::unique_ptr<placo_leg_ik::PlacoLegIkSolver> foot_solver;
    std::unique_ptr<placo_leg_ik::PlacoLegIkSolver> upper_solver;
  };

  LegBranchSolvers & branch(Side side);
  LimbIkResult runLegIk(
    std::unique_ptr<placo_leg_ik::PlacoLegIkSolver> & solver,
    const placo_leg_ik::PlacoLegIkSolverParams & params,
    LegBranchMode mode,
    const std::vector<double> & seed,
    const Eigen::Affine3d & foot_target_world,
    const Eigen::Affine3d & base_world);
  bool candidateAccepted(
    const std::string & label,
    const std::vector<double> & seed,
    const LimbIkResult & result,
    SolverMonitor & monitor) const;
  bool stanceContactSatisfied(
    const LegTargetSet & targets,
    FullBodyKinematicsInterface & kinematics,
    SolverMonitor & monitor) const;
  void restoreAcceptedLegs(
    JointState & selected,
    const JointState & accepted_positions,
    SolverMonitor & monitor) const;

  const FullIkConfig & config_;
  PostureTargetManager posture_targets_;
  SideArray<LegBranchSolvers> branches_;
  bool accepted_legs_ = false;
  std::string last_posture_event_status_ = "none";
};

}  // namespace full_ik_solver
