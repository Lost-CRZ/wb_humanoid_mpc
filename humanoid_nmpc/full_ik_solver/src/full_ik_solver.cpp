#include <pinocchio/fwd.hpp>

#include "full_ik_solver/full_ik_solver.hpp"

#include <array>
#include <chrono>
#include <iomanip>
#include <sstream>

#include <humanoid_ik_common/ik_candidate_validator.hpp>

namespace full_ik_solver
{
namespace
{

using placo::model::RobotWrapper;
using placo_leg_ik::PlacoLegIkSolver;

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

std::string buttonStatus(const PicoPostureButtons & buttons)
{
  std::ostringstream stream;
  stream << "buttons=A" << (buttons.a ? 1 : 0)
         << " B" << (buttons.b ? 1 : 0)
         << " X" << (buttons.x ? 1 : 0)
         << " Y" << (buttons.y ? 1 : 0);
  return stream.str();
}

std::vector<Eigen::Vector2d> convexHull(std::vector<Eigen::Vector2d> points)
{
  std::sort(points.begin(), points.end(), [](const auto & lhs, const auto & rhs) {
    if (lhs.x() == rhs.x()) {
      return lhs.y() < rhs.y();
    }
    return lhs.x() < rhs.x();
  });
  points.erase(std::unique(points.begin(), points.end(), [](const auto & lhs, const auto & rhs) {
    return (lhs - rhs).norm() < 1e-9;
  }), points.end());

  if (points.size() <= 2) {
    return points;
  }

  std::vector<Eigen::Vector2d> hull;
  for (const auto & point : points) {
    while (hull.size() >= 2 && cross(hull[hull.size() - 2], hull.back(), point) <= 0.0) {
      hull.pop_back();
    }
    hull.push_back(point);
  }

  const auto lower_size = hull.size();
  for (auto it = points.rbegin() + 1; it != points.rend(); ++it) {
    while (hull.size() > lower_size && cross(hull[hull.size() - 2], hull.back(), *it) <= 0.0) {
      hull.pop_back();
    }
    hull.push_back(*it);
  }
  hull.pop_back();
  return hull;
}

std::vector<Eigen::Vector2d> footCorners(
  const Eigen::Affine3d & foot_pose,
  const SupportPolygonConfig & config)
{
  const double x_min = config.foot_x_min + config.com_margin;
  const double x_max = config.foot_x_max - config.com_margin;
  const double y_half = config.foot_y_half_width - config.com_margin;
  if (x_min >= x_max || y_half <= 0.0) {
    throw std::runtime_error("support polygon dimensions are invalid after com_margin");
  }

  const Eigen::Matrix3d rotation = yawOnlyRotation(foot_pose.rotation());
  const std::array<Eigen::Vector3d, 4> local = {
    Eigen::Vector3d{x_min, -y_half, 0.0},
    Eigen::Vector3d{x_min, y_half, 0.0},
    Eigen::Vector3d{x_max, -y_half, 0.0},
    Eigen::Vector3d{x_max, y_half, 0.0},
  };

  std::vector<Eigen::Vector2d> corners;
  corners.reserve(local.size());
  for (const auto & corner : local) {
    const Eigen::Vector3d world = foot_pose.translation() + rotation * corner;
    corners.emplace_back(world.x(), world.y());
  }
  return corners;
}

}  // namespace

FullIkSolver::FullIkSolver(const FullIkConfig & config)
: config_(config)
{
  posture_targets_ = std::make_unique<PostureTargetManager>(config_.posture);
  left_arm_worker_ = std::make_unique<ArmIkWorker>(
    "left arm", config_.left_arm, config_.arm_candidate_check);
  right_arm_worker_ = std::make_unique<ArmIkWorker>(
    "right arm", config_.right_arm, config_.arm_candidate_check);
  left_foot_leg_branch_solver_ = std::make_unique<PlacoLegIkSolver>(config_.left_leg);
  right_foot_leg_branch_solver_ = std::make_unique<PlacoLegIkSolver>(config_.right_leg);
  left_upper_leg_params_ = config_.left_leg;
  right_upper_leg_params_ = config_.right_leg;
  left_upper_leg_params_.ee_frame = config_.base_frame;
  right_upper_leg_params_.ee_frame = config_.base_frame;
  left_upper_leg_params_.anchor_contact_frame = true;
  right_upper_leg_params_.anchor_contact_frame = true;
  left_upper_leg_branch_solver_ = std::make_unique<PlacoLegIkSolver>(left_upper_leg_params_);
  right_upper_leg_branch_solver_ = std::make_unique<PlacoLegIkSolver>(right_upper_leg_params_);

  const auto clean_urdf = stripGeometryBlocks(readFile(config_.full_urdf_path));
  robot_ = std::make_unique<RobotWrapper>(
    config_.full_urdf_path, RobotWrapper::Flags::IGNORE_COLLISIONS, clean_urdf);
  robot_->reset();
  robot_->update_kinematics();
  const auto frames = robot_->frame_names();
  available_frames_.insert(frames.begin(), frames.end());

  accepted_left_arm_positions_.assign(config_.left_arm.joint_names.size(), 0.0);
  accepted_right_arm_positions_.assign(config_.right_arm.joint_names.size(), 0.0);
  accepted_left_leg_positions_ = config_.initial_left_leg_positions;
  accepted_right_leg_positions_ = config_.initial_right_leg_positions;
}

FullIkSolver::~FullIkSolver()
{
  stop();
}

void FullIkSolver::start()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (running_) {
    return;
  }
  running_ = true;
  left_arm_worker_->start();
  right_arm_worker_->start();
  worker_ = std::thread([this]() { solveLoop(); });
}

void FullIkSolver::stop()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!running_) {
      return;
    }
    running_ = false;
  }
  wakeup_.notify_all();
  if (worker_.joinable()) {
    worker_.join();
  }
  if (left_arm_worker_) {
    left_arm_worker_->stop();
  }
  if (right_arm_worker_) {
    right_arm_worker_->stop();
  }
}

void FullIkSolver::setInput(const FullIkInput & input)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_input_ = input;
    has_input_ = true;
    input_dirty_ = true;
  }
  wakeup_.notify_one();
}

std::optional<FullIkOutput> FullIkSolver::latestOutput() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return latest_output_;
}

void FullIkSolver::solveLoop()
{
  const auto period = std::chrono::duration<double>(1.0 / config_.solver_thread_hz);
  while (true) {
    FullIkInput input;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      wakeup_.wait_for(lock, period, [this]() { return !running_ || input_dirty_; });
      if (!running_) {
        break;
      }
      if (!has_input_) {
        continue;
      }
      input = latest_input_;
      input_dirty_ = false;
    }

    auto output = computeOnce(input);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      latest_output_ = std::move(output);
    }
  }
}

FullIkOutput FullIkSolver::computeOnce(const FullIkInput & input)
{
  ensureInitialized(input);

  const auto left_leg_seed = seedOrFallback(
    input.left_leg_seed, accepted_left_leg_positions_, config_.left_leg.joint_names.size());
  const auto right_leg_seed = seedOrFallback(
    input.right_leg_seed, accepted_right_leg_positions_, config_.right_leg.joint_names.size());
  const auto left_arm_seed = seedOrFallback(
    input.left_arm_seed, accepted_left_arm_positions_, config_.left_arm.joint_names.size());
  const auto right_arm_seed = seedOrFallback(
    input.right_arm_seed, accepted_right_arm_positions_, config_.right_arm.joint_names.size());

  auto targets = posture_targets_->update(
    posture_targets_->acceptedTargets().base_world,
    posture_targets_->acceptedTargets().left_foot_world,
    posture_targets_->acceptedTargets().right_foot_world,
    input.buttons,
    input.time);

  auto selected_left_leg = left_leg_seed;
  auto selected_right_leg = right_leg_seed;
  std::string status = buttonStatus(input.buttons) + "; posture=" + targets.status;

  if (targets.has_command) {
    const auto branch_mode =
      targets.has_height_command ? LegBranchMode::UpperTarget : LegBranchMode::FootTarget;
    auto & left_solver =
      targets.has_height_command ? left_upper_leg_branch_solver_ : left_foot_leg_branch_solver_;
    auto & right_solver =
      targets.has_height_command ? right_upper_leg_branch_solver_ : right_foot_leg_branch_solver_;
    const auto & left_params =
      targets.has_height_command ? left_upper_leg_params_ : config_.left_leg;
    const auto & right_params =
      targets.has_height_command ? right_upper_leg_params_ : config_.right_leg;
    auto left_leg_result = runLegIk(
      left_solver, left_params, branch_mode,
      left_leg_seed, targets.left_foot_world, targets.base_world);
    auto right_leg_result = runLegIk(
      right_solver, right_params, branch_mode,
      right_leg_seed, targets.right_foot_world, targets.base_world);

    const bool left_ok = candidateAccepted(
      "left leg", config_.leg_candidate_check, left_leg_seed, left_leg_result, status);
    const bool right_ok = candidateAccepted(
      "right leg", config_.leg_candidate_check, right_leg_seed, right_leg_result, status);

    if (left_ok && right_ok) {
      selected_left_leg = std::move(left_leg_result.positions);
      selected_right_leg = std::move(right_leg_result.positions);
      setRobotState(targets.base_world, selected_left_leg, selected_right_leg, left_arm_seed, right_arm_seed);
      const auto com = robot_->com_world();
      const auto polygon = supportPolygon(targets.left_foot_world, targets.right_foot_world);
      const bool stance_ok = stanceContactSatisfied(targets, status);
      if (stance_ok && pointInsideConvexPolygon(Eigen::Vector2d(com.x(), com.y()), polygon)) {
        posture_targets_->accept(targets);
        accepted_left_leg_positions_ = selected_left_leg;
        accepted_right_leg_positions_ = selected_right_leg;
        accepted_legs_ = true;
        status += "; posture accepted";
      } else if (!stance_ok) {
        targets = posture_targets_->acceptedTargets();
        selected_left_leg = accepted_left_leg_positions_;
        selected_right_leg = accepted_right_leg_positions_;
        status += "; posture rejected: stance contact";
      } else {
        targets = posture_targets_->acceptedTargets();
        selected_left_leg = accepted_left_leg_positions_;
        selected_right_leg = accepted_right_leg_positions_;
        status += "; posture rejected: CoM outside support polygon";
      }
    } else {
      targets = posture_targets_->acceptedTargets();
      selected_left_leg = accepted_left_leg_positions_;
      selected_right_leg = accepted_right_leg_positions_;
      status += "; posture rejected: leg IK";
    }
    last_posture_event_status_ = status;
  } else if (accepted_legs_) {
    selected_left_leg = accepted_left_leg_positions_;
    selected_right_leg = accepted_right_leg_positions_;
    status += "; last_posture_event=" + last_posture_event_status_;
  }

  setRobotState(targets.base_world, selected_left_leg, selected_right_leg, left_arm_seed, right_arm_seed);
  const auto torso_world = getFrame(config_.torso_frame).value_or(Eigen::Affine3d::Identity());

  left_arm_worker_->setSeedIfUninitialized(left_arm_seed);
  right_arm_worker_->setSeedIfUninitialized(right_arm_seed);
  left_arm_worker_->setTarget(
    input.left_hand_target_world.has_value() ?
    std::optional<Eigen::Affine3d>(torso_world.inverse() * input.left_hand_target_world.value()) :
    std::nullopt,
    input.left_elbow_target_world.has_value() ?
    std::optional<Eigen::Vector3d>((torso_world.inverse() * input.left_elbow_target_world.value()).translation()) :
    std::nullopt);
  right_arm_worker_->setTarget(
    input.right_hand_target_world.has_value() ?
    std::optional<Eigen::Affine3d>(torso_world.inverse() * input.right_hand_target_world.value()) :
    std::nullopt,
    input.right_elbow_target_world.has_value() ?
    std::optional<Eigen::Vector3d>((torso_world.inverse() * input.right_elbow_target_world.value()).translation()) :
    std::nullopt);

  auto selected_left_arm = left_arm_worker_->latestPositions();
  auto selected_right_arm = right_arm_worker_->latestPositions();
  status += "; left_arm=" + left_arm_worker_->latestStatus();
  status += "; right_arm=" + right_arm_worker_->latestStatus();

  setRobotState(targets.base_world, selected_left_leg, selected_right_leg, selected_left_arm, selected_right_arm);
  auto com = robot_->com_world();
  const auto polygon = supportPolygon(targets.left_foot_world, targets.right_foot_world);
  bool support_ok = pointInsideConvexPolygon(Eigen::Vector2d(com.x(), com.y()), polygon);

  if (!support_ok && config_.scale_arm_update_when_outside && accepted_arms_) {
    const auto filtered = filterArmUpdateInsideSupport(
      targets.base_world, selected_left_leg, selected_right_leg,
      selected_left_arm, selected_right_arm, polygon);
    if (filtered.has_value()) {
      selected_left_arm = filtered->left;
      selected_right_arm = filtered->right;
      setRobotState(
        targets.base_world, selected_left_leg, selected_right_leg, selected_left_arm, selected_right_arm);
      com = robot_->com_world();
      support_ok = pointInsideConvexPolygon(Eigen::Vector2d(com.x(), com.y()), polygon);
      std::ostringstream alpha_stream;
      alpha_stream << std::fixed << std::setprecision(2) << filtered->alpha;
      status += "; support filter scaled arm update alpha=" + alpha_stream.str();
    }
  }

  if (!support_ok && config_.hold_arm_update_when_outside) {
    selected_left_arm = accepted_arms_ ? accepted_left_arm_positions_ : left_arm_seed;
    selected_right_arm = accepted_arms_ ? accepted_right_arm_positions_ : right_arm_seed;
    setRobotState(
      targets.base_world, selected_left_leg, selected_right_leg, selected_left_arm, selected_right_arm);
    com = robot_->com_world();
    support_ok = pointInsideConvexPolygon(Eigen::Vector2d(com.x(), com.y()), polygon);
    status += "; support filter held arm update";
  }

  if (support_ok) {
    accepted_left_arm_positions_ = selected_left_arm;
    accepted_right_arm_positions_ = selected_right_arm;
    accepted_arms_ = true;
  } else {
    status += "; WARNING CoM outside support polygon";
  }

  FullIkOutput output;
  output.base_target = targets.base_world;
  output.left_foot_target_world = targets.left_foot_world;
  output.right_foot_target_world = targets.right_foot_world;
  output.left_leg_positions = std::move(selected_left_leg);
  output.right_leg_positions = std::move(selected_right_leg);
  output.left_arm_positions = std::move(selected_left_arm);
  output.right_arm_positions = std::move(selected_right_arm);
  output.com_world = com;
  output.support_polygon = polygon;
  output.left_hand_target_world = input.left_hand_target_world;
  output.right_hand_target_world = input.right_hand_target_world;
  output.status = std::move(status);
  return output;
}

FullIkSolver::LimbIkResult FullIkSolver::runLegIk(
  std::unique_ptr<PlacoLegIkSolver> & solver,
  const placo_leg_ik::PlacoLegIkSolverParams & params,
  LegBranchMode mode,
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
    result.target_pose =
      mode == LegBranchMode::UpperTarget ?
      foot_target_world.inverse() * base_world :
      base_world.inverse() * foot_target_world;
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

bool FullIkSolver::candidateAccepted(
  const std::string & label,
  const IkCandidateCheckParams & params,
  const std::vector<double> & seed,
  const LimbIkResult & result,
  std::string & status) const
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

  const auto check = humanoid_ik_common::IkCandidateValidator::validate(params, input);
  if (!check.accepted) {
    status += "; " + check.reason;
  }
  return check.accepted;
}

bool FullIkSolver::stanceContactSatisfied(
  const LegTargetSet & targets,
  std::string & status) const
{
  const auto left_foot = getFrame(config_.left_leg.ee_frame);
  const auto right_foot = getFrame(config_.right_leg.ee_frame);
  if (!left_foot.has_value() || !right_foot.has_value()) {
    status += "; stance contact rejected: missing foot frame";
    return false;
  }

  const auto check_foot = [this, &status](
    const std::string & label,
    const Eigen::Affine3d & solved,
    const Eigen::Affine3d & target) {
      const Eigen::Vector2d solved_xy(solved.translation().x(), solved.translation().y());
      const Eigen::Vector2d target_xy(target.translation().x(), target.translation().y());
      const double xy_error = (solved_xy - target_xy).norm();
      const double z_error = std::abs(solved.translation().z() - target.translation().z());
      if (xy_error > config_.posture.stance_xy_tolerance ||
        z_error > config_.posture.stance_z_tolerance)
      {
        std::ostringstream stream;
        stream << "; " << label << " stance error xy=" << std::fixed << std::setprecision(4)
               << xy_error << " z=" << z_error;
        status += stream.str();
        return false;
      }
      return true;
    };

  const bool left_ok = check_foot("left", left_foot.value(), targets.left_foot_world);
  const bool right_ok = check_foot("right", right_foot.value(), targets.right_foot_world);
  return left_ok && right_ok;
}

std::optional<FullIkSolver::ArmFilterResult> FullIkSolver::filterArmUpdateInsideSupport(
  const Eigen::Affine3d & base_world,
  const std::vector<double> & left_leg,
  const std::vector<double> & right_leg,
  const std::vector<double> & candidate_left,
  const std::vector<double> & candidate_right,
  const std::vector<Eigen::Vector2d> & support_polygon)
{
  if (!accepted_arms_) {
    return std::nullopt;
  }

  setRobotState(
    base_world, left_leg, right_leg, accepted_left_arm_positions_, accepted_right_arm_positions_);
  auto com = robot_->com_world();
  if (!pointInsideConvexPolygon(Eigen::Vector2d(com.x(), com.y()), support_polygon)) {
    return std::nullopt;
  }

  double lower = 0.0;
  double upper = 1.0;
  for (int i = 0; i < config_.support.filter_iterations; ++i) {
    const double alpha = 0.5 * (lower + upper);
    const auto left = interpolateJoints(accepted_left_arm_positions_, candidate_left, alpha);
    const auto right = interpolateJoints(accepted_right_arm_positions_, candidate_right, alpha);
    setRobotState(base_world, left_leg, right_leg, left, right);
    com = robot_->com_world();
    if (pointInsideConvexPolygon(Eigen::Vector2d(com.x(), com.y()), support_polygon)) {
      lower = alpha;
    } else {
      upper = alpha;
    }
  }

  ArmFilterResult result;
  result.alpha = lower;
  result.left = interpolateJoints(accepted_left_arm_positions_, candidate_left, lower);
  result.right = interpolateJoints(accepted_right_arm_positions_, candidate_right, lower);
  return result;
}

void FullIkSolver::ensureInitialized(const FullIkInput & input)
{
  if (initialized_) {
    return;
  }

  const auto left_leg = seedOrFallback(
    input.left_leg_seed, config_.initial_left_leg_positions, config_.left_leg.joint_names.size());
  const auto right_leg = seedOrFallback(
    input.right_leg_seed, config_.initial_right_leg_positions, config_.right_leg.joint_names.size());
  const auto left_arm = seedOrFallback(
    input.left_arm_seed, accepted_left_arm_positions_, config_.left_arm.joint_names.size());
  const auto right_arm = seedOrFallback(
    input.right_arm_seed, accepted_right_arm_positions_, config_.right_arm.joint_names.size());

  const auto base = initialBasePose();
  setRobotState(base, left_leg, right_leg, left_arm, right_arm);
  const auto left_foot = getFrame(config_.left_leg.ee_frame).value_or(Eigen::Affine3d::Identity());
  const auto right_foot = getFrame(config_.right_leg.ee_frame).value_or(Eigen::Affine3d::Identity());
  auto initialized_targets = posture_targets_->update(base, left_foot, right_foot, {}, input.time);
  posture_targets_->accept(initialized_targets);

  accepted_left_leg_positions_ = left_leg;
  accepted_right_leg_positions_ = right_leg;
  accepted_left_arm_positions_ = left_arm;
  accepted_right_arm_positions_ = right_arm;
  accepted_legs_ = true;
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
  const std::vector<double> & left_leg,
  const std::vector<double> & right_leg,
  const std::vector<double> & left_arm,
  const std::vector<double> & right_arm)
{
  robot_->set_T_world_fbase(base);
  setRobotJoints(config_.left_leg.joint_names, left_leg);
  setRobotJoints(config_.right_leg.joint_names, right_leg);
  setRobotJoints(config_.left_arm.joint_names, left_arm);
  setRobotJoints(config_.right_arm.joint_names, right_arm);
  robot_->update_kinematics();
}

void FullIkSolver::setRobotJoints(const std::vector<std::string> & names, const std::vector<double> & values)
{
  for (size_t i = 0; i < names.size() && i < values.size(); ++i) {
    robot_->set_joint(names[i], values[i]);
  }
}

std::optional<Eigen::Affine3d> FullIkSolver::getFrame(const std::string & frame) const
{
  if (available_frames_.find(frame) == available_frames_.end()) {
    return std::nullopt;
  }
  return robot_->get_T_world_frame(frame);
}

std::vector<Eigen::Vector2d> FullIkSolver::supportPolygon(
  const Eigen::Affine3d & left_foot_world,
  const Eigen::Affine3d & right_foot_world) const
{
  auto points = footCorners(left_foot_world, config_.support);
  auto right_points = footCorners(right_foot_world, config_.support);
  points.insert(points.end(), right_points.begin(), right_points.end());
  return convexHull(std::move(points));
}

}  // namespace full_ik_solver
