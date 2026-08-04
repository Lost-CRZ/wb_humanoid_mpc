#include "full_ik_solver/leg/leg_posture_solver.hpp"

#include <iomanip>
#include <sstream>

#include <humanoid_ik_common/ik_candidate_validator.hpp>

#include "full_ik_solver/support/support_polygon_filter.hpp"

namespace full_ik_solver
{

using placo_leg_ik::PlacoLegIkSolver;

LegPostureSolver::LegPostureSolver(const FullIkConfig & config)
: config_(config),
  posture_targets_(config.posture)
{
  // Height and spacing commands both solve stance foot pose relative to the
  // candidate pelvis pose. The published base target remains the single source
  // of truth for pelvis height.
  for (const Side side : allSides()) {
    branch(side).solver = std::make_unique<PlacoLegIkSolver>(config_.legParams(side));
  }
}

// ============================================================================
// Posture Target Layer
// ============================================================================

void LegPostureSolver::initializeAcceptedTargets(
  const Eigen::Affine3d & base_world,
  const FootPoseSet & foot_world,
  double time)
{
  LegTargetSet initialized_targets = posture_targets_.update(base_world, foot_world, {}, time);
  posture_targets_.accept(initialized_targets);
  accepted_legs_ = true;
}

LegTargetSet LegPostureSolver::postureTargets(const FullIkInput & input)
{
  // The target manager proposes base/foot candidates only. Candidate acceptance
  // is handled by solve(), after IK and full-body checks.
  const LegTargetSet & accepted_targets = posture_targets_.acceptedTargets();
  return posture_targets_.update(
    accepted_targets.base_world,
    accepted_targets.foot_world,
    input.buttons,
    input.time);
}

// ============================================================================
// Leg Solve Layer
// ============================================================================

void LegPostureSolver::solve(
  LegTargetSet & targets,
  const JointState & seed,
  JointState & selected,
  JointState & accepted_positions,
  FullBodyKinematicsInterface & kinematics,
  const SupportPolygonFilter & support_filter,
  SolverMonitor & monitor)
{
  if (!targets.has_command) {
    restoreAcceptedLegs(selected, accepted_positions);
    monitor.append("last_posture_event=" + last_posture_event_status_);
    return;
  }

  SideArray<LimbIkResult> leg_result;
  SideArray<bool> leg_ok = {false, false};
  for (const Side side : allSides()) {
    LegBranchSolvers & side_branch = branch(side);
    bySide(leg_result, side) = runLegIk(
      side_branch.solver,
      config_.legParams(side),
      seed.leg(side),
      targets.foot(side),
      targets.base_world);

    bySide(leg_ok, side) = candidateAccepted(
      sideName(side) + " leg",
      seed.leg(side),
      bySide(leg_result, side),
      monitor);
  }

  if (!bySide(leg_ok, Side::Left) || !bySide(leg_ok, Side::Right)) {
    targets = posture_targets_.acceptedTargets();
    restoreAcceptedLegs(selected, accepted_positions);
    monitor.append("posture rejected: leg IK");
    last_posture_event_status_ = monitor.text();
    return;
  }

  for (const Side side : allSides()) {
    selected.leg(side) = std::move(bySide(leg_result, side).positions);
  }

  // ==========================================================================
  // Candidate Check Layer
  // ==========================================================================

  kinematics.setRobotState(targets.base_world, selected);
  const Eigen::Vector3d com = kinematics.comWorld();
  const std::vector<Eigen::Vector2d> polygon = support_filter.supportPolygon(targets.foot_world);
  const bool stance_ok = stanceContactSatisfied(targets, kinematics, monitor);
  const bool com_ok = pointInsideConvexPolygon(Eigen::Vector2d(com.x(), com.y()), polygon);

  // ==========================================================================
  // Commit Or Restore Layer
  // ==========================================================================

  if (stance_ok && com_ok) {
    posture_targets_.accept(targets);
    for (const Side side : allSides()) {
      accepted_positions.leg(side) = selected.leg(side);
    }
    accepted_legs_ = true;
    monitor.append("posture accepted");
  } else {
    targets = posture_targets_.acceptedTargets();
    restoreAcceptedLegs(selected, accepted_positions);
    monitor.append(stance_ok ? "posture rejected: CoM outside support polygon" :
      "posture rejected: stance contact");
  }

  last_posture_event_status_ = monitor.text();
}

// ============================================================================
// Leg Branch IK
// ============================================================================

LegPostureSolver::LimbIkResult LegPostureSolver::runLegIk(
  std::unique_ptr<PlacoLegIkSolver> & solver,
  const placo_leg_ik::PlacoLegIkSolverParams & params,
  const std::vector<double> & seed,
  const Eigen::Affine3d & foot_target_world,
  const Eigen::Affine3d & base_world)
{
  LimbIkResult result;
  result.positions = seed;
  try {
    if (!solver) {
      solver = std::make_unique<PlacoLegIkSolver>(params);
    }

    solver->setJointPositions(seed);
    result.seed_ee_pose = solver->currentEePose();

    result.target_pose = base_world.inverse() * foot_target_world;

    solver->setTargetPose(result.target_pose);
    for (int i = 0; i < config_.leg_steps_per_tick; ++i) {
      solver->step();
    }

    result.positions = solver->jointPositions();
    result.candidate_ee_pose = solver->currentEePose();
  } catch (const std::exception & e) {
    result.failure_reason = e.what();
    solver = std::make_unique<PlacoLegIkSolver>(params);
  }

  return result;
}

// ============================================================================
// Candidate Check Helpers
// ============================================================================

bool LegPostureSolver::candidateAccepted(
  const std::string & label,
  const std::vector<double> & seed,
  const LimbIkResult & result,
  SolverMonitor & monitor) const
{
  humanoid_ik_common::IkCandidateCheckInput input;
  input.label = label;
  input.seed_joints = seed;
  input.candidate_joints = result.positions;
  input.seed_ee_pose = result.seed_ee_pose;
  input.candidate_ee_pose = result.candidate_ee_pose;
  input.target_pose = result.target_pose;
  input.failure_reason = result.failure_reason;
  input.has_target = result.has_target;

  const humanoid_ik_common::IkCandidateCheckResult check =
    humanoid_ik_common::IkCandidateValidator::validate(config_.leg_candidate_check, input);
  std::ostringstream stream;
  stream << label << " branch=FootTarget"
         << " max_delta=" << std::fixed << std::setprecision(4) << check.max_joint_delta
         << " limit=" << config_.leg_candidate_check.max_joint_delta;
  if (check.accepted) {
    stream << " accepted";
  } else {
    stream << " rejected: " << check.reason;
  }
  monitor.append(stream.str());
  return check.accepted;
}

bool LegPostureSolver::stanceContactSatisfied(
  const LegTargetSet & targets,
  FullBodyKinematicsInterface & kinematics,
  SolverMonitor & monitor) const
{
  bool ok = true;
  for (const Side side : allSides()) {
    const std::optional<Eigen::Affine3d> foot = kinematics.frame(config_.legParams(side).ee_frame);
    if (!foot.has_value()) {
      monitor.append("stance contact rejected: missing " + sideName(side) + " foot frame");
      ok = false;
      continue;
    }

    const Eigen::Vector2d solved_xy(foot->translation().x(), foot->translation().y());
    const Eigen::Vector2d target_xy(targets.foot(side).translation().x(), targets.foot(side).translation().y());
    const double xy_error = (solved_xy - target_xy).norm();
    const double z_error = std::abs(foot->translation().z() - targets.foot(side).translation().z());
    if (xy_error > config_.posture.stance_xy_tolerance ||
      z_error > config_.posture.stance_z_tolerance)
    {
      std::ostringstream stream;
      stream << sideName(side) << " stance error xy=" << std::fixed << std::setprecision(4)
             << xy_error << " z=" << z_error;
      monitor.append(stream.str());
      ok = false;
    }
  }

  return ok;
}

void LegPostureSolver::restoreAcceptedLegs(
  JointState & selected,
  const JointState & accepted_positions) const
{
  if (accepted_legs_) {
    for (const Side side : allSides()) {
      selected.leg(side) = accepted_positions.leg(side);
    }
  }
}

LegPostureSolver::LegBranchSolvers & LegPostureSolver::branch(Side side)
{
  return bySide(branches_, side);
}

}  // namespace full_ik_solver
