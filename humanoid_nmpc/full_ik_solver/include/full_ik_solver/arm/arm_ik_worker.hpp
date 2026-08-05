#pragma once

#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>

#include "full_ik_solver/common.hpp"

namespace full_ik_solver
{

// ArmIkWorker owns one PlaCo arm IK solver and its solving thread.
//
// Input:
// - Initial joint seed, torso-frame hand target, optional torso-frame elbow target.
//
// Output:
// - Latest accepted arm joint position/velocity vectors and centralized status string.
//
// Main public API:
// - start()/stop() own the worker thread.
// - setSeedIfUninitialized() initializes accepted state once.
// - setTarget() updates the worker target buffer.
// - latestPositions()/latestVelocities()/latestStatus() sample accepted output.
//
// Target/core function:
// - solveLoop() repeatedly solves, validates, and commits or rejects arm IK.
class ArmIkWorker
{
public:
  ArmIkWorker(
    std::string label,
    const PlacoArmIkSolverParams & params,
    const IkCandidateCheckParams & candidate_check);
  ~ArmIkWorker();

  ArmIkWorker(const ArmIkWorker &) = delete;
  ArmIkWorker & operator=(const ArmIkWorker &) = delete;

  void start();
  void stop();
  void setSeedIfUninitialized(const std::vector<double> & seed);
  void setTarget(
    const std::optional<Eigen::Affine3d> & target_torso,
    const std::optional<Eigen::Vector3d> & elbow_target_torso);
  std::vector<double> latestPositions() const;
  std::vector<double> latestVelocities() const;
  std::string latestStatus() const;

private:
  void solveLoop();
  bool validateCandidate(
    const std::vector<double> & seed,
    const std::vector<double> & candidate,
    const Eigen::Affine3d & seed_pose,
    const Eigen::Affine3d & candidate_pose,
    const Eigen::Affine3d & target_pose,
    std::string & reason) const;

  std::string label_;
  PlacoArmIkSolverParams params_;
  IkCandidateCheckParams candidate_check_;

  std::unique_ptr<placo_arm_ik::PlacoArmIkSolver> solver_;
  mutable std::mutex mutex_;
  std::condition_variable wakeup_;
  std::thread worker_;
  bool running_ = false;
  bool target_dirty_ = false;
  bool initialized_ = false;
  std::optional<Eigen::Affine3d> target_torso_;
  std::optional<Eigen::Vector3d> elbow_target_torso_;
  std::vector<double> accepted_positions_;
  std::vector<double> accepted_velocities_;
  std::string status_ = "not initialized";
};

}  // namespace full_ik_solver
