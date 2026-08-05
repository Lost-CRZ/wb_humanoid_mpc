#pragma once

#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>

namespace placo_arm_ik
{

struct PlacoArmIkSolverParams
{
  std::string urdf_path;
  std::string ee_frame;
  std::string elbow_frame;
  std::vector<std::string> joint_names;
  bool use_elbow_task = false;
  double hz = 0.0;
  double position_weight = 0.0;
  double orientation_weight = 0.0;
  double elbow_position_weight = 0.0;
  double regularization_weight = 0.0;
  double joint_velocity_limit = 0.0;
  double position_deadband = 0.0;
  double orientation_deadband = 0.0;
  double elbow_position_deadband = 0.0;
};

class PlacoArmIkSolver
{
public:
  explicit PlacoArmIkSolver(const PlacoArmIkSolverParams & params);
  ~PlacoArmIkSolver();

  PlacoArmIkSolver(const PlacoArmIkSolver &) = delete;
  PlacoArmIkSolver & operator=(const PlacoArmIkSolver &) = delete;

  const Eigen::Affine3d & targetPose() const;
  Eigen::Affine3d currentEePose() const;
  void setTargetPose(const Eigen::Affine3d & target_pose);
  void setElbowTargetPosition(const Eigen::Vector3d & target_position);
  void setJointPositions(const std::vector<double> & positions);
  void step();
  std::vector<double> jointPositions() const;
  std::vector<double> jointVelocities() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace placo_arm_ik
