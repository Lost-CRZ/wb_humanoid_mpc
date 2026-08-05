#include <pinocchio/fwd.hpp>

#include "full_ik_solver/full_ik_solver.hpp"

namespace full_ik_solver
{
namespace
{

// ============================================================================
// Local Helpers
// ============================================================================

using placo::model::RobotWrapper;

std::vector<double> seedOrFallback(
  const std::vector<double> & seed,
  const std::vector<double> & fallback,
  size_t expected_size)
{
  if (seed.size() == expected_size) {
    return seed;
  }
  if (fallback.size() == expected_size) {
    return fallback;
  }
  return std::vector<double>(expected_size, 0.0);
}

JointState zeroVelocityLike(const FullIkConfig & config)
{
  JointState velocities;
  for (const Side side : allSides()) {
    velocities.arm(side).assign(config.armParams(side).joint_names.size(), 0.0);
    velocities.leg(side).assign(config.legParams(side).joint_names.size(), 0.0);
  }
  return velocities;
}

}  // namespace

// ============================================================================
// Lifecycle And Worker Thread
// ============================================================================

FullIkSolver::FullIkSolver(const FullIkConfig & config)
: config_(config)
{
  arm_group_ = std::make_unique<ArmIkGroup>(config_);
  leg_posture_solver_ = std::make_unique<LegPostureSolver>(config_);
  support_filter_ = std::make_unique<SupportPolygonFilter>(config_);

  const std::string clean_urdf = stripGeometryBlocks(readFile(config_.full_urdf_path));
  robot_ = std::make_unique<RobotWrapper>(
    config_.full_urdf_path, RobotWrapper::Flags::IGNORE_COLLISIONS, clean_urdf);
  robot_->reset();
  robot_->update_kinematics();
  const std::vector<std::string> frames = robot_->frame_names();
  available_frames_.insert(frames.begin(), frames.end());

  for (const Side side : allSides()) {
    accepted_positions_.arm(side).assign(config_.armParams(side).joint_names.size(), 0.0);
    accepted_positions_.leg(side) = config_.initialLegPositions(side);
  }

  thread_manager_ = std::make_unique<FullIkThreadManager>(
    config_.solver_thread_hz,
    [this](const FullIkInput & input) { return computeOnce(input); });
}

FullIkSolver::~FullIkSolver()
{
  stop();
}

void FullIkSolver::start()
{
  arm_group_->start();
  thread_manager_->start();
}

void FullIkSolver::stop()
{
  if (thread_manager_) {
    thread_manager_->stop();
  }
  if (arm_group_) {
    arm_group_->stop();
  }
}

void FullIkSolver::setInput(const FullIkInput & input)
{
  thread_manager_->setInput(input);
}

std::optional<FullIkOutput> FullIkSolver::latestOutput() const
{
  return thread_manager_->latestOutput();
}

// ============================================================================
// Main Solve Pass
// ============================================================================

FullIkOutput FullIkSolver::computeOnce(const FullIkInput & input)
{
  ensureInitialized(input);

  JointState seed = seedState(input);
  LegTargetSet targets = leg_posture_solver_->postureTargets(input);
  SolverMonitor monitor(input.buttons, targets.status);
  JointState selected = seed;
  JointState velocities = zeroVelocityLike(config_);

  leg_posture_solver_->solve(
    targets, seed, selected, accepted_positions_, *this, *support_filter_, monitor);
  updateArmStage(input, targets, seed, selected, velocities, monitor);

  const JointState selectedBeforeSupport = selected;
  std::vector<Eigen::Vector2d> polygon;
  const Eigen::Vector3d com = applySupportStage(targets, seed, selected, polygon, monitor);
  for (const Side side : allSides()) {
    if (selected.arm(side) != selectedBeforeSupport.arm(side)) {
      velocities.arm(side).assign(config_.armParams(side).joint_names.size(), 0.0);
    }
  }

  return makeOutput(input, targets, std::move(selected), std::move(velocities), com, polygon, monitor);
}

JointState FullIkSolver::seedState(const FullIkInput & input) const
{
  // Prefer fresh ROS joint-state seeds when available. If the node is running
  // without hardware/sim feedback, fall back to the last accepted state.
  JointState seed;

  for (const Side side : allSides()) {
    seed.leg(side) = seedOrFallback(
      input.legSeed(side),
      accepted_positions_.leg(side),
      config_.legParams(side).joint_names.size());

    seed.arm(side) = seedOrFallback(
      input.armSeed(side),
      accepted_positions_.arm(side),
      config_.armParams(side).joint_names.size());
  }

  return seed;
}

void FullIkSolver::updateArmStage(
  const FullIkInput & input,
  const LegTargetSet & targets,
  const JointState & seed,
  JointState & selected,
  JointState & velocities,
  SolverMonitor & monitor)
{
  setRobotState(targets.base_world, selected);
  const Eigen::Affine3d torso_world = frame(config_.torso_frame).value_or(Eigen::Affine3d::Identity());
  const std::optional<Eigen::Affine3d> anchor_world =
    input.targets_are_anchor_relative ? frame(config_.target_anchor_frame) : std::nullopt;

  // Arm workers run independently. This stage only updates targets and samples
  // their latest internally accepted joint positions.
  const SideArray<std::string> arm_status =
    arm_group_->updateTargetsAndSample(input, torso_world, anchor_world, seed, selected, velocities);
  for (const Side side : allSides()) {
    monitor.append(sideName(side) + "_arm=" + bySide(arm_status, side));
  }
}

Eigen::Vector3d FullIkSolver::applySupportStage(
  const LegTargetSet & targets,
  const JointState & seed,
  JointState & selected,
  std::vector<Eigen::Vector2d> & support_polygon,
  SolverMonitor & monitor)
{
  return support_filter_->apply(
    targets,
    seed,
    selected,
    accepted_positions_,
    accepted_arms_,
    support_polygon,
    *this,
    monitor);
}

FullIkOutput FullIkSolver::makeOutput(
  const FullIkInput & input,
  const LegTargetSet & targets,
  JointState selected,
  JointState velocities,
  const Eigen::Vector3d & com,
  const std::vector<Eigen::Vector2d> & support_polygon,
  const SolverMonitor & monitor) const
{
  FullIkOutput output;
  output.base_target = targets.base_world;
  output.foot_target_world = targets.foot_world;
  output.positions = std::move(selected);
  output.velocities = std::move(velocities);
  output.com_world = com;
  output.support_polygon = support_polygon;
  output.hand_target_world = input.hand_target_world;
  output.status = monitor.text();
  return output;
}

// Full-Body Model State Helpers
// ============================================================================

void FullIkSolver::ensureInitialized(const FullIkInput & input)
{
  if (initialized_) {
    return;
  }

  JointState initial;
  for (const Side side : allSides()) {
    initial.leg(side) = seedOrFallback(
      input.legSeed(side),
      config_.initialLegPositions(side),
      config_.legParams(side).joint_names.size());
    initial.arm(side) = seedOrFallback(
      input.armSeed(side),
      accepted_positions_.arm(side),
      config_.armParams(side).joint_names.size());
  }

  const Eigen::Affine3d base = initialBasePose();
  setRobotState(base, initial);
  FootPoseSet foot_world;
  for (const Side side : allSides()) {
    bySide(foot_world, side) =
      frame(config_.legParams(side).ee_frame).value_or(Eigen::Affine3d::Identity());
  }
  leg_posture_solver_->initializeAcceptedTargets(base, foot_world, input.time);

  accepted_positions_ = initial;
  accepted_arms_ = true;
  initialized_ = true;
}

Eigen::Affine3d FullIkSolver::initialBasePose() const
{
  Eigen::Affine3d base = Eigen::Affine3d::Identity();
  base.translation().z() = config_.initial_base_height;
  return base;
}

void FullIkSolver::setRobotState(
  const Eigen::Affine3d & base,
  const JointState & positions)
{
  robot_->set_T_world_fbase(base);
  for (const Side side : allSides()) {
    setRobotJoints(
      config_.legParams(side).joint_names,
      positions.leg(side));
    setRobotJoints(
      config_.armParams(side).joint_names,
      positions.arm(side));
  }
  robot_->update_kinematics();
}

void FullIkSolver::setRobotJoints(const std::vector<std::string> & names, const std::vector<double> & values)
{
  for (size_t i = 0; i < names.size() && i < values.size(); ++i) {
    robot_->set_joint(names[i], values[i]);
  }
}

std::optional<Eigen::Affine3d> FullIkSolver::frame(const std::string & frame_name) const
{
  if (available_frames_.find(frame_name) == available_frames_.end()) {
    return std::nullopt;
  }
  return robot_->get_T_world_frame(frame_name);
}

Eigen::Vector3d FullIkSolver::comWorld() const
{
  return robot_->com_world();
}

}  // namespace full_ik_solver
