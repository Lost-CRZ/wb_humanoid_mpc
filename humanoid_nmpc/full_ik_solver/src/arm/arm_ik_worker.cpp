#include "full_ik_solver/arm/arm_ik_worker.hpp"

#include <chrono>
#include <exception>
#include <utility>

#include <humanoid_ik_common/ik_candidate_validator.hpp>

namespace full_ik_solver
{

ArmIkWorker::ArmIkWorker(
  std::string label,
  const PlacoArmIkSolverParams & params,
  const IkCandidateCheckParams & candidate_check)
: label_(std::move(label)),
  params_(params),
  candidate_check_(candidate_check),
  solver_(std::make_unique<placo_arm_ik::PlacoArmIkSolver>(params))
{
  accepted_positions_.assign(params_.joint_names.size(), 0.0);
  accepted_velocities_.assign(params_.joint_names.size(), 0.0);
}

ArmIkWorker::~ArmIkWorker()
{
  stop();
}

void ArmIkWorker::start()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (running_) {
    return;
  }
  running_ = true;
  worker_ = std::thread([this]() { solveLoop(); });
}

void ArmIkWorker::stop()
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
}

void ArmIkWorker::setSeedIfUninitialized(const std::vector<double> & seed)
{
  if (seed.size() != params_.joint_names.size()) {
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  if (initialized_) {
    return;
  }
  accepted_positions_ = seed;
  accepted_velocities_.assign(params_.joint_names.size(), 0.0);
  initialized_ = true;
  status_ = "initialized";
  wakeup_.notify_one();
}

void ArmIkWorker::setTarget(
  const std::optional<Eigen::Affine3d> & target_torso,
  const std::optional<Eigen::Vector3d> & elbow_target_torso)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    target_torso_ = target_torso;
    elbow_target_torso_ = elbow_target_torso;
    target_dirty_ = true;
  }
  wakeup_.notify_one();
}

std::vector<double> ArmIkWorker::latestPositions() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return accepted_positions_;
}

std::vector<double> ArmIkWorker::latestVelocities() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return accepted_velocities_;
}

std::string ArmIkWorker::latestStatus() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return status_;
}

void ArmIkWorker::solveLoop()
{
  const std::chrono::duration<double> period(1.0 / params_.hz);
  while (true) {
    std::optional<Eigen::Affine3d> target;
    std::optional<Eigen::Vector3d> elbow_target;
    std::vector<double> seed;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      wakeup_.wait_for(lock, period, [this]() { return !running_ || target_dirty_; });
      if (!running_) {
        break;
      }
      target_dirty_ = false;
      if (!initialized_) {
        continue;
      }
      target = target_torso_;
      elbow_target = elbow_target_torso_;
      seed = accepted_positions_;
    }

    if (!target.has_value()) {
      std::lock_guard<std::mutex> lock(mutex_);
      accepted_velocities_.assign(params_.joint_names.size(), 0.0);
      status_ = "holding: no target";
      continue;
    }

    try {
      // Set the accepted seed, solve one IK step toward the buffered target,
      // then validate before committing the candidate as accepted state.
      solver_->setJointPositions(seed);
      const Eigen::Affine3d seed_pose = solver_->currentEePose();
      solver_->setTargetPose(target.value());
      if (params_.use_elbow_task && elbow_target.has_value()) {
        solver_->setElbowTargetPosition(elbow_target.value());
      }
      solver_->step();
      const std::vector<double> candidate = solver_->jointPositions();
      const std::vector<double> candidate_velocity = solver_->jointVelocities();
      const Eigen::Affine3d candidate_pose = solver_->currentEePose();

      std::string rejection_reason;
      if (validateCandidate(seed, candidate, seed_pose, candidate_pose, target.value(), rejection_reason)) {
        std::lock_guard<std::mutex> lock(mutex_);
        accepted_positions_ = candidate;
        accepted_velocities_ = candidate_velocity;
        status_ = "accepted";
      } else {
        solver_->setJointPositions(seed);
        std::lock_guard<std::mutex> lock(mutex_);
        accepted_velocities_.assign(params_.joint_names.size(), 0.0);
        status_ = rejection_reason;
      }
    } catch (const std::exception & e) {
      try {
        solver_->setJointPositions(seed);
      } catch (const std::exception &) {
      }
      std::lock_guard<std::mutex> lock(mutex_);
      accepted_velocities_.assign(params_.joint_names.size(), 0.0);
      status_ = std::string("rejected: ") + e.what();
    }
  }
}

bool ArmIkWorker::validateCandidate(
  const std::vector<double> & seed,
  const std::vector<double> & candidate,
  const Eigen::Affine3d & seed_pose,
  const Eigen::Affine3d & candidate_pose,
  const Eigen::Affine3d & target_pose,
  std::string & reason) const
{
  humanoid_ik_common::IkCandidateCheckInput input;
  input.label = label_;
  input.seed_joints = seed;
  input.candidate_joints = candidate;
  input.seed_ee_pose = seed_pose;
  input.candidate_ee_pose = candidate_pose;
  input.target_pose = target_pose;

  const humanoid_ik_common::IkCandidateCheckResult result =
    humanoid_ik_common::IkCandidateValidator::validate(candidate_check_, input);
  reason = result.reason;
  return result.accepted;
}

}  // namespace full_ik_solver
