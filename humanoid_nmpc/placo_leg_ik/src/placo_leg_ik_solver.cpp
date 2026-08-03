#include <pinocchio/fwd.hpp>

#include "placo_leg_ik/placo_leg_ik_solver.hpp"

#include <cmath>
#include <fstream>
#include <regex>
#include <stdexcept>

#include <Eigen/Geometry>
#include <placo/kinematics/kinematics_solver.h>
#include <placo/model/robot_wrapper.h>

namespace placo_leg_ik
{
namespace
{

// ============================================================================
// Local Math And URDF Helpers
// ============================================================================

using placo::kinematics::FrameTask;
using placo::kinematics::KinematicsSolver;
using placo::kinematics::OrientationTask;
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

Eigen::Matrix3d yawOnlyRotation(const Eigen::Matrix3d & rotation)
{
  const double yaw = std::atan2(rotation(1, 0), rotation(0, 0));
  return Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
}

Eigen::Affine3d flattenFootOrientation(Eigen::Affine3d pose)
{
  pose.linear() = yawOnlyRotation(pose.linear());
  return pose;
}

}  // namespace

// ============================================================================
// Solver Implementation Storage
// ============================================================================

struct PlacoLegIkSolver::Impl
{
  explicit Impl(const PlacoLegIkSolverParams & input_params)
  : params(input_params)
  {
    if (params.urdf_path.empty()) {
      throw std::runtime_error("robot.urdf_path must not be empty");
    }
    if (params.ee_frame.empty()) {
      throw std::runtime_error("robot.ee_frame must not be empty");
    }
    if (params.anchor_contact_frame && params.contact_frame.empty()) {
      throw std::runtime_error("robot.contact_frame must not be empty when anchor_contact_frame is true");
    }
    if (params.use_knee_task && params.knee_frame.empty()) {
      throw std::runtime_error("robot.knee_frame must not be empty when target.use_knee is true");
    }
    if (params.joint_names.empty()) {
      throw std::runtime_error("joint_names must not be empty");
    }
    if (params.hz <= 0.0 || params.joint_velocity_limit <= 0.0) {
      throw std::runtime_error("solver.hz and solver.joint_velocity_limit must be positive");
    }
    if (params.position_weight < 0.0 || params.orientation_weight < 0.0 ||
      params.knee_position_weight < 0.0 || params.regularization_weight < 0.0)
    {
      throw std::runtime_error("solver weights must be non-negative");
    }
    if (params.position_deadband < 0.0 || params.orientation_deadband < 0.0 ||
      params.knee_position_deadband < 0.0)
    {
      throw std::runtime_error("solver deadband thresholds must be non-negative");
    }

    const auto clean_urdf = stripGeometryBlocks(readFile(params.urdf_path));
    robot = std::make_unique<RobotWrapper>(
      params.urdf_path, RobotWrapper::Flags::IGNORE_COLLISIONS, clean_urdf);
    robot->reset();
    if (params.enforce_velocity_limits) {
      robot->set_velocity_limits(params.joint_velocity_limit);
    }
    robot->update_kinematics();
    if (params.anchor_contact_frame) {
      // Height posture branch: keep the stance contact frame fixed in world and
      // solve the upper frame target relative to that anchored contact.
      contact_pose = Eigen::Affine3d::Identity();
      robot->set_T_world_frame(params.contact_frame, contact_pose);
      robot->update_kinematics();
    }

    solver = std::make_unique<KinematicsSolver>(*robot);
    solver->dt = 1.0 / params.hz;

    // Normal foot IK keeps the floating base movable. Anchored-contact mode
    // masks the floating base so the contact constraint is the hard reference.
    solver->mask_fbase(!params.anchor_contact_frame);
    solver->enable_joint_limits(true);
    solver->enable_velocity_limits(params.enforce_velocity_limits);

    target_pose = flattenFootOrientation(robot->get_T_world_frame(params.ee_frame));
    target_task = solver->add_frame_task(params.ee_frame, target_pose);
    if (params.anchor_contact_frame) {
      target_task.configure("upper_target", "hard", params.position_weight, params.orientation_weight);
      contact_anchor_task = solver->add_frame_task(params.contact_frame, contact_pose);
      contact_anchor_task.configure("contact_anchor", "hard", 1.0, 1.0);
    } else {
      // Lateral posture branch: the foot is the end-effector target, while
      // roll/pitch are hard-constrained flat on the XY ground plane.
      target_task.configure("foot_target", "soft", params.position_weight, params.orientation_weight);
      flat_orientation_task = &solver->add_orientation_task(params.ee_frame, target_pose.rotation());
      flat_orientation_task->configure("flat_foot_orientation", "hard", 1.0);
      flat_orientation_task->mask.set_axises("xy", "task");
    }
    if (params.use_knee_task) {
      knee_target_position = robot->get_T_world_frame(params.knee_frame).translation();
      Eigen::Affine3d knee_target = Eigen::Affine3d::Identity();
      knee_target.translation() = knee_target_position;
      knee_task = solver->add_frame_task(params.knee_frame, knee_target);
      knee_task.configure("knee_guide", "soft", params.knee_position_weight, 0.0);
    }
    solver->add_regularization_task(params.regularization_weight);
  }

  PlacoLegIkSolverParams params;
  std::unique_ptr<RobotWrapper> robot;
  std::unique_ptr<KinematicsSolver> solver;
  FrameTask target_task;
  FrameTask contact_anchor_task;
  FrameTask knee_task;
  OrientationTask* flat_orientation_task = nullptr;
  Eigen::Affine3d target_pose = Eigen::Affine3d::Identity();
  Eigen::Affine3d contact_pose = Eigen::Affine3d::Identity();
  Eigen::Vector3d knee_target_position = Eigen::Vector3d::Zero();
};

// ============================================================================
// Public Solver API
// ============================================================================

PlacoLegIkSolver::PlacoLegIkSolver(const PlacoLegIkSolverParams & params)
: impl_(std::make_unique<Impl>(params))
{
}

PlacoLegIkSolver::~PlacoLegIkSolver() = default;

const Eigen::Affine3d & PlacoLegIkSolver::targetPose() const
{
  return impl_->target_pose;
}

Eigen::Affine3d PlacoLegIkSolver::currentEePose() const
{
  return impl_->robot->get_T_world_frame(impl_->params.ee_frame);
}

void PlacoLegIkSolver::setTargetPose(const Eigen::Affine3d & target_pose)
{
  impl_->target_pose = flattenFootOrientation(target_pose);
}

void PlacoLegIkSolver::setKneeTargetPosition(const Eigen::Vector3d & target_position)
{
  impl_->knee_target_position = target_position;
}

void PlacoLegIkSolver::setJointPositions(const std::vector<double> & positions)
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
  if (impl_->params.anchor_contact_frame) {
    // set_joint() can move the anchored branch root numerically. Re-apply the
    // contact frame before the next step so failed candidates cannot drift contact.
    impl_->robot->set_T_world_frame(impl_->params.contact_frame, impl_->contact_pose);
    impl_->robot->update_kinematics();
  }
}

void PlacoLegIkSolver::step()
{
  const Eigen::Affine3d current_pose = impl_->robot->get_T_world_frame(impl_->params.ee_frame);
  const double position_error =
    (impl_->target_pose.translation() - current_pose.translation()).norm();
  const double angle_error = orientationError(current_pose, impl_->target_pose);
  double knee_position_error = 0.0;
  if (impl_->params.use_knee_task) {
    knee_position_error =
      (impl_->knee_target_position -
      impl_->robot->get_T_world_frame(impl_->params.knee_frame).translation()).norm();
  }
  if (position_error <= impl_->params.position_deadband &&
    angle_error <= impl_->params.orientation_deadband &&
    knee_position_error <= impl_->params.knee_position_deadband)
  {
    return;
  }

  impl_->target_task.set_T_world_frame(impl_->target_pose);
  if (impl_->params.anchor_contact_frame) {
    // Contact remains hard-constrained for every solve step in upper-target mode.
    impl_->contact_anchor_task.set_T_world_frame(impl_->contact_pose);
  }
  if (impl_->flat_orientation_task != nullptr) {
    impl_->flat_orientation_task->R_world_frame = impl_->target_pose.rotation();
  }
  if (impl_->params.use_knee_task) {
    Eigen::Affine3d knee_target = Eigen::Affine3d::Identity();
    knee_target.translation() = impl_->knee_target_position;
    impl_->knee_task.set_T_world_frame(knee_target);
  }
  impl_->solver->solve(true);
  impl_->robot->update_kinematics();
}

std::vector<double> PlacoLegIkSolver::jointPositions() const
{
  std::vector<double> positions;
  positions.reserve(impl_->params.joint_names.size());
  for (const auto & joint : impl_->params.joint_names) {
    positions.push_back(impl_->robot->get_joint(joint));
  }
  return positions;
}

}  // namespace placo_leg_ik
