#pragma once

#include <condition_variable>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <mutex>
#include <thread>
#include <vector>

#include <pinocchio/fwd.hpp>
#include <Eigen/Geometry>
#include <placo/model/robot_wrapper.h>
#include <placo_arm_ik/placo_arm_ik_solver.hpp>
#include <placo_leg_ik/placo_leg_ik_solver.hpp>

#include "full_ik_solver/arm_ik_worker.hpp"
#include "full_ik_solver/common.hpp"
#include "full_ik_solver/posture_target_manager.hpp"

namespace full_ik_solver
{

class FullIkSolver
{
public:
  explicit FullIkSolver(const FullIkConfig & config);
  ~FullIkSolver();

  FullIkSolver(const FullIkSolver &) = delete;
  FullIkSolver & operator=(const FullIkSolver &) = delete;

  void start();
  void stop();
  void setInput(const FullIkInput & input);
  std::optional<FullIkOutput> latestOutput() const;

private:
  struct ArmFilterResult
  {
    std::vector<double> left;
    std::vector<double> right;
    double alpha = 0.0;
  };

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
    FootTarget,
    UpperTarget,
  };

  LimbIkResult runLegIk(
    std::unique_ptr<placo_leg_ik::PlacoLegIkSolver> & solver,
    const placo_leg_ik::PlacoLegIkSolverParams & params,
    LegBranchMode mode,
    const std::vector<double> & seed,
    const Eigen::Affine3d & foot_target_world,
    const Eigen::Affine3d & base_world);
  bool candidateAccepted(
    const std::string & label,
    const IkCandidateCheckParams & params,
    const std::vector<double> & seed,
    const LimbIkResult & result,
    std::string & status) const;
  bool stanceContactSatisfied(
    const LegTargetSet & targets,
    std::string & status) const;

  std::optional<ArmFilterResult> filterArmUpdateInsideSupport(
    const Eigen::Affine3d & base_world,
    const std::vector<double> & left_leg,
    const std::vector<double> & right_leg,
    const std::vector<double> & candidate_left,
    const std::vector<double> & candidate_right,
    const std::vector<Eigen::Vector2d> & support_polygon);

  void ensureInitialized(const FullIkInput & input);
  Eigen::Affine3d initialBasePose() const;
  void setRobotState(
    const Eigen::Affine3d & base,
    const std::vector<double> & left_leg,
    const std::vector<double> & right_leg,
    const std::vector<double> & left_arm,
    const std::vector<double> & right_arm);
  void setRobotJoints(const std::vector<std::string> & names, const std::vector<double> & values);
  std::optional<Eigen::Affine3d> getFrame(const std::string & frame) const;
  std::vector<Eigen::Vector2d> supportPolygon(
    const Eigen::Affine3d & left_foot_world,
    const Eigen::Affine3d & right_foot_world) const;
  void solveLoop();
  FullIkOutput computeOnce(const FullIkInput & input);

  FullIkConfig config_;
  std::unique_ptr<PostureTargetManager> posture_targets_;
  std::unique_ptr<ArmIkWorker> left_arm_worker_;
  std::unique_ptr<ArmIkWorker> right_arm_worker_;
  placo_leg_ik::PlacoLegIkSolverParams left_upper_leg_params_;
  placo_leg_ik::PlacoLegIkSolverParams right_upper_leg_params_;
  std::unique_ptr<placo_leg_ik::PlacoLegIkSolver> left_foot_leg_branch_solver_;
  std::unique_ptr<placo_leg_ik::PlacoLegIkSolver> right_foot_leg_branch_solver_;
  std::unique_ptr<placo_leg_ik::PlacoLegIkSolver> left_upper_leg_branch_solver_;
  std::unique_ptr<placo_leg_ik::PlacoLegIkSolver> right_upper_leg_branch_solver_;
  std::unique_ptr<placo::model::RobotWrapper> robot_;
  std::set<std::string> available_frames_;

  bool initialized_ = false;
  bool accepted_arms_ = false;
  bool accepted_legs_ = false;
  std::string last_posture_event_status_ = "none";
  std::vector<double> accepted_left_arm_positions_;
  std::vector<double> accepted_right_arm_positions_;
  std::vector<double> accepted_left_leg_positions_;
  std::vector<double> accepted_right_leg_positions_;

  mutable std::mutex mutex_;
  std::condition_variable wakeup_;
  std::thread worker_;
  bool running_ = false;
  bool has_input_ = false;
  bool input_dirty_ = false;
  FullIkInput latest_input_;
  std::optional<FullIkOutput> latest_output_;
};

}  // namespace full_ik_solver
