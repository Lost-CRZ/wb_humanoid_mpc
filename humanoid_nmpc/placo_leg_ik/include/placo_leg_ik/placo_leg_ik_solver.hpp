#pragma once

#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>

namespace placo_leg_ik
{

struct PlacoLegIkSolverParams
{
  std::string urdf_path;
  std::string ee_frame;
  std::string contact_frame;
  std::string knee_frame;
  std::vector<std::string> joint_names;
  bool use_knee_task = false;
  bool anchor_contact_frame = false;
  bool enforce_velocity_limits = false;
  double hz = 0.0;
  double position_weight = 0.0;
  double orientation_weight = 0.0;
  double knee_position_weight = 0.0;
  double regularization_weight = 0.0;
  double joint_velocity_limit = 0.0;
  double position_deadband = 0.0;
  double orientation_deadband = 0.0;
  double knee_position_deadband = 0.0;
};

class PlacoLegIkSolver
{
public:
  explicit PlacoLegIkSolver(const PlacoLegIkSolverParams & params);
  ~PlacoLegIkSolver();

  PlacoLegIkSolver(const PlacoLegIkSolver &) = delete;
  PlacoLegIkSolver & operator=(const PlacoLegIkSolver &) = delete;

  const Eigen::Affine3d & targetPose() const;
  Eigen::Affine3d currentEePose() const;
  void setTargetPose(const Eigen::Affine3d & target_pose);
  void setKneeTargetPosition(const Eigen::Vector3d & target_position);
  void setJointPositions(const std::vector<double> & positions);
  void step();
  std::vector<double> jointPositions() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace placo_leg_ik
