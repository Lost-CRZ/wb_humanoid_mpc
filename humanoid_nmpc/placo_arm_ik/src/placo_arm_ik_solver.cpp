#include <pinocchio/fwd.hpp>

#include "placo_arm_ik/placo_arm_ik_solver.hpp"

#include <cmath>
#include <fstream>
#include <regex>
#include <stdexcept>

#include <Eigen/Geometry>
#include <placo/kinematics/kinematics_solver.h>
#include <placo/model/robot_wrapper.h>

namespace placo_arm_ik
{
namespace
{

using placo::kinematics::FrameTask;
using placo::kinematics::KinematicsSolver;
using placo::model::RobotWrapper;

std::string readFile(const std::string & path)
{
  std::ifstream in(path);
  if (!in) {
    throw std::runtime_error("failed to open " + path);
  }
  return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

std::string stripGeometryBlocks(std::string urdf)
{
  urdf = std::regex_replace(urdf, std::regex(R"(<visual\b[^>]*>[\s\S]*?</visual>)"), "");
  urdf = std::regex_replace(urdf, std::regex(R"(<collision\b[^>]*>[\s\S]*?</collision>)"), "");
  return urdf;
}

double orientationError(
  const Eigen::Affine3d & current_pose,
  const Eigen::Affine3d & target_pose)
{
  const Eigen::AngleAxisd delta(current_pose.rotation().transpose() * target_pose.rotation());
  return std::abs(delta.angle());
}

}  // namespace

struct PlacoArmIkSolver::Impl
{
  explicit Impl(const PlacoArmIkSolverParams & input_params)
  : params(input_params)
  {
    if (params.urdf_path.empty()) {
      throw std::runtime_error("robot.urdf_path must not be empty");
    }
    if (params.ee_frame.empty()) {
      throw std::runtime_error("robot.ee_frame must not be empty");
    }
    if (params.use_elbow_task && params.elbow_frame.empty()) {
      throw std::runtime_error("robot.elbow_frame must not be empty when target.use_elbow is true");
    }
    if (params.joint_names.empty()) {
      throw std::runtime_error("joint_names must not be empty");
    }
    if (params.hz <= 0.0 || params.joint_velocity_limit <= 0.0) {
      throw std::runtime_error("solver.hz and solver.joint_velocity_limit must be positive");
    }
    if (params.position_weight < 0.0 || params.orientation_weight < 0.0 ||
      params.elbow_position_weight < 0.0 || params.regularization_weight < 0.0)
    {
      throw std::runtime_error("solver weights must be non-negative");
    }
    if (params.position_deadband < 0.0 || params.orientation_deadband < 0.0 ||
      params.elbow_position_deadband < 0.0)
    {
      throw std::runtime_error("solver deadband thresholds must be non-negative");
    }

    const auto clean_urdf = stripGeometryBlocks(readFile(params.urdf_path));
    robot = std::make_unique<RobotWrapper>(
      params.urdf_path, RobotWrapper::Flags::IGNORE_COLLISIONS, clean_urdf);
    robot->reset();
    robot->set_velocity_limits(params.joint_velocity_limit);
    robot->update_kinematics();

    solver = std::make_unique<KinematicsSolver>(*robot);
    solver->dt = 1.0 / params.hz;
    solver->mask_fbase(true);
    solver->enable_joint_limits(true);
    solver->enable_velocity_limits(true);

    target_pose = robot->get_T_world_frame(params.ee_frame);
    target_task = solver->add_frame_task(params.ee_frame, target_pose);
    target_task.configure("end_effector_target", "soft", params.position_weight, params.orientation_weight);
    if (params.use_elbow_task) {
      elbow_target_position = robot->get_T_world_frame(params.elbow_frame).translation();
      Eigen::Affine3d elbow_target = Eigen::Affine3d::Identity();
      elbow_target.translation() = elbow_target_position;
      elbow_task = solver->add_frame_task(params.elbow_frame, elbow_target);
      elbow_task.configure("elbow_guide", "soft", params.elbow_position_weight, 0.0);
    }
    solver->add_regularization_task(params.regularization_weight);
  }

  PlacoArmIkSolverParams params;
  std::unique_ptr<RobotWrapper> robot;
  std::unique_ptr<KinematicsSolver> solver;
  FrameTask target_task;
  FrameTask elbow_task;
  Eigen::Affine3d target_pose = Eigen::Affine3d::Identity();
  Eigen::Vector3d elbow_target_position = Eigen::Vector3d::Zero();
};

PlacoArmIkSolver::PlacoArmIkSolver(const PlacoArmIkSolverParams & params)
: impl_(std::make_unique<Impl>(params))
{
}

PlacoArmIkSolver::~PlacoArmIkSolver() = default;

const Eigen::Affine3d & PlacoArmIkSolver::targetPose() const
{
  return impl_->target_pose;
}

Eigen::Affine3d PlacoArmIkSolver::currentEePose() const
{
  return impl_->robot->get_T_world_frame(impl_->params.ee_frame);
}

void PlacoArmIkSolver::setTargetPose(const Eigen::Affine3d & target_pose)
{
  impl_->target_pose = target_pose;
}

void PlacoArmIkSolver::setElbowTargetPosition(const Eigen::Vector3d & target_position)
{
  impl_->elbow_target_position = target_position;
}

void PlacoArmIkSolver::setJointPositions(const std::vector<double> & positions)
{
  if (positions.size() != impl_->params.joint_names.size()) {
    throw std::runtime_error("setJointPositions expected " +
      std::to_string(impl_->params.joint_names.size()) + " positions, got " +
      std::to_string(positions.size()));
  }

  for (size_t i = 0; i < positions.size(); ++i) {
    impl_->robot->set_joint(impl_->params.joint_names[i], positions[i]);
  }
  impl_->robot->update_kinematics();
}

void PlacoArmIkSolver::step()
{
  const Eigen::Affine3d current_pose = impl_->robot->get_T_world_frame(impl_->params.ee_frame);
  const double position_error =
    (impl_->target_pose.translation() - current_pose.translation()).norm();
  const double angle_error = orientationError(current_pose, impl_->target_pose);
  double elbow_position_error = 0.0;
  if (impl_->params.use_elbow_task) {
    elbow_position_error =
      (impl_->elbow_target_position -
      impl_->robot->get_T_world_frame(impl_->params.elbow_frame).translation()).norm();
  }
  if (position_error <= impl_->params.position_deadband &&
    angle_error <= impl_->params.orientation_deadband &&
    elbow_position_error <= impl_->params.elbow_position_deadband)
  {
    for (const auto & joint : impl_->params.joint_names) {
      impl_->robot->set_joint_velocity(joint, 0.0);
    }
    return;
  }

  impl_->target_task.set_T_world_frame(impl_->target_pose);
  if (impl_->params.use_elbow_task) {
    Eigen::Affine3d elbow_target = Eigen::Affine3d::Identity();
    elbow_target.translation() = impl_->elbow_target_position;
    impl_->elbow_task.set_T_world_frame(elbow_target);
  }
  impl_->solver->solve(true);
  impl_->robot->update_kinematics();
}

std::vector<double> PlacoArmIkSolver::jointPositions() const
{
  std::vector<double> positions;
  positions.reserve(impl_->params.joint_names.size());
  for (const auto & joint : impl_->params.joint_names) {
    positions.push_back(impl_->robot->get_joint(joint));
  }
  return positions;
}

std::vector<double> PlacoArmIkSolver::jointVelocities() const
{
  std::vector<double> velocities;
  velocities.reserve(impl_->params.joint_names.size());
  for (const auto & joint : impl_->params.joint_names) {
    velocities.push_back(impl_->robot->get_joint_velocity(joint));
  }
  return velocities;
}

}  // namespace placo_arm_ik
