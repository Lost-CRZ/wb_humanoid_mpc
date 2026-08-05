#include "dynamic_qp/AnkleDynamicQP.h"

#include <yaml-cpp/yaml.h>

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/multibody/joint/joint-free-flyer.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <utility>

namespace ulh_low_level_controller
{

namespace
{

constexpr double kMinimumHessianDiagonal = 1.0e-9;

double readRequiredDouble(const YAML::Node & node, const std::string & key)
{
  if (!node || !node[key]) {
    throw std::runtime_error("Missing required AnkleDynamicsQP config key: " + key);
  }
  return node[key].as<double>();
}

double readOptionalDouble(
  const YAML::Node & node,
  const std::string & key,
  const double fallback)
{
  return node && node[key] ? node[key].as<double>() : fallback;
}

Eigen::Vector3d readRequiredVector3(const YAML::Node & node, const std::string & key)
{
  if (!node || !node[key] || !node[key].IsSequence() || node[key].size() != 3U) {
    throw std::runtime_error("AnkleDynamicsQP config key must be a 3-vector: " + key);
  }
  return {
    node[key][0].as<double>(),
    node[key][1].as<double>(),
    node[key][2].as<double>()};
}

bool isSolved(const proxsuite::proxqp::QPSolverOutput status)
{
  return
    status == proxsuite::proxqp::QPSolverOutput::PROXQP_SOLVED ||
    status == proxsuite::proxqp::QPSolverOutput::PROXQP_SOLVED_CLOSEST_PRIMAL_FEASIBLE;
}

double approachZero(const double value, const double maximum_delta)
{
  if (value > maximum_delta) {
    return value - maximum_delta;
  }
  if (value < -maximum_delta) {
    return value + maximum_delta;
  }
  return 0.0;
}

}  // namespace

AnkleDynamicsQP::AnkleDynamicsQP(
  const std::string & controller_config_path,
  const std::string & model_info_path,
  const std::string & combined_robot_urdf,
  RobotBackEndInterface & robot_backend,
  const double running_hz)
: AnkleDynamicsQP(
    loadConfig(controller_config_path, model_info_path),
    combined_robot_urdf,
    robot_backend,
    running_hz)
{
}

AnkleDynamicsQP::AnkleDynamicsQP(
  RuntimeConfig runtime_config,
  const std::string & combined_robot_urdf,
  RobotBackEndInterface & robot_backend,
  const double running_hz)
: config_(std::move(runtime_config.controller)),
  robot_backend_(robot_backend),
  model_(buildCombinedModel(combined_robot_urdf)),
  data_(model_),
  model_state_{
    pinocchio::neutral(model_),
    Eigen::VectorXd::Zero(model_.nv),
    Eigen::VectorXd::Zero(model_.nv)}
{
  if (!std::isfinite(running_hz) || running_hz <= 0.0) {
    throw std::invalid_argument("AnkleDynamicsQP rate must be positive and finite");
  }
  if (!std::isfinite(config_.nominal_dt) || config_.nominal_dt <= 0.0) {
    throw std::invalid_argument("AnkleDynamicsQP nominal dt must be positive and finite");
  }
  if (!std::isfinite(config_.g1_mass) || config_.g1_mass <= 0.0) {
    throw std::invalid_argument("AnkleDynamicsQP G1 mass must be positive and finite");
  }
  if (!std::isfinite(config_.friction_mu) || config_.friction_mu <= 0.0) {
    throw std::invalid_argument("AnkleDynamicsQP friction coefficient must be positive");
  }
  if (config_.min_normal_force < 0.0 ||
    config_.max_normal_force < config_.min_normal_force)
  {
    throw std::invalid_argument("AnkleDynamicsQP normal-force bounds are invalid");
  }
  if (config_.max_roll_moment <= 0.0) {
    throw std::invalid_argument("AnkleDynamicsQP roll-moment limit must be positive");
  }
  if (std::abs(std::abs(config_.left_ankle_moment_sign) - 1.0) > 1.0e-12 ||
    std::abs(std::abs(config_.right_ankle_moment_sign) - 1.0) > 1.0e-12)
  {
    throw std::invalid_argument("AnkleDynamicsQP ankle moment signs must be +1 or -1");
  }
  if (!std::isfinite(config_.hip_feedforward_coefficient) ||
    config_.hip_feedforward_coefficient < 0.0 ||
    !std::isfinite(config_.ankle_feedforward_coefficient) ||
    config_.ankle_feedforward_coefficient < 0.0)
  {
    throw std::invalid_argument(
            "AnkleDynamicsQP feed-forward coefficients must be finite and non-negative");
  }

  period_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(1.0 / running_hz));
  if (period_.count() <= 0) {
    throw std::invalid_argument("AnkleDynamicsQP period is below clock resolution");
  }

  initializeModelMappings();
  qp_ = std::make_unique<proxsuite::proxqp::dense::QP<double>>(6, 0, 8);
  qp_->settings.eps_abs = 1.0e-8;
  qp_->settings.eps_rel = 1.0e-8;
  qp_->settings.max_iter = 50;
}

AnkleDynamicsQP::~AnkleDynamicsQP()
{
  stop();
}

AnkleDynamicsQP::RuntimeConfig AnkleDynamicsQP::loadConfig(
  const std::string & controller_config_path,
  const std::string & model_info_path)
{
  RuntimeConfig loaded;
  auto & config = loaded.controller;

  const auto controller_root = YAML::LoadFile(controller_config_path);
  const auto controller = controller_root["ankle_dynamics_qp"];
  if (!controller) {
    throw std::runtime_error("Controller YAML must contain ankle_dynamics_qp root");
  }

  config.nominal_dt = readOptionalDouble(controller, "qp_dt", config.nominal_dt);
  config.module_roll_kp =
    readOptionalDouble(controller, "module_roll_kp", config.module_roll_kp);
  config.module_roll_kd =
    readOptionalDouble(controller, "module_roll_kd", config.module_roll_kd);
  config.module_roll_weight =
    readOptionalDouble(controller, "module_roll_weight", config.module_roll_weight);
  config.g1_lateral_weight =
    readOptionalDouble(controller, "g1_lateral_weight", config.g1_lateral_weight);
  config.g1_vertical_weight =
    readOptionalDouble(controller, "g1_vertical_weight", config.g1_vertical_weight);
  config.g1_roll_weight =
    readOptionalDouble(controller, "g1_roll_weight", config.g1_roll_weight);
  config.symmetric_load_weight =
    readOptionalDouble(controller, "symmetric_load_weight", config.symmetric_load_weight);
  config.force_regularization_weight =
    readOptionalDouble(
    controller, "force_regularization_weight", config.force_regularization_weight);
  config.moment_regularization_weight =
    readOptionalDouble(
    controller, "moment_regularization_weight", config.moment_regularization_weight);
  config.wrench_rate_weight =
    readOptionalDouble(controller, "wrench_rate_weight", config.wrench_rate_weight);
  config.friction_mu = readOptionalDouble(controller, "friction_mu", config.friction_mu);
  config.min_normal_force =
    readOptionalDouble(controller, "min_normal_force", config.min_normal_force);
  config.max_normal_force =
    readOptionalDouble(controller, "max_normal_force", config.max_normal_force);
  config.max_roll_moment =
    readOptionalDouble(controller, "max_roll_moment", config.max_roll_moment);
  config.left_ankle_moment_sign =
    readOptionalDouble(
    controller, "left_ankle_moment_sign", config.left_ankle_moment_sign);
  config.right_ankle_moment_sign =
    readOptionalDouble(
    controller, "right_ankle_moment_sign", config.right_ankle_moment_sign);
  config.hip_feedforward_coefficient =
    readOptionalDouble(
    controller, "hip_feedforward_coefficient", config.hip_feedforward_coefficient);
  config.ankle_feedforward_coefficient =
    readOptionalDouble(
    controller, "ankle_feedforward_coefficient", config.ankle_feedforward_coefficient);
  config.failure_ramp_rate =
    readOptionalDouble(controller, "failure_ramp_rate", config.failure_ramp_rate);
  config.failure_timeout =
    readOptionalDouble(controller, "failure_timeout", config.failure_timeout);

  const auto model_root = YAML::LoadFile(model_info_path);
  const auto model = model_root["/**"] ? model_root["/**"]["ros__parameters"] : YAML::Node();
  if (!model) {
    throw std::runtime_error("Model info YAML must contain /**/ros__parameters root");
  }
  config.gravity = readRequiredDouble(model, "gravity");
  config.g1_mass = readRequiredDouble(model, "g1_payload_mass");
  config.g1_com_base = readRequiredVector3(model, "g1_payload_com_base");
  config.wheel_radius = readRequiredDouble(model, "wheel_radius");

  const std::array<double, 14> positive_values{
    config.nominal_dt,
    config.gravity,
    config.g1_mass,
    config.wheel_radius,
    config.module_roll_kp,
    config.module_roll_weight,
    config.g1_lateral_weight,
    config.g1_vertical_weight,
    config.g1_roll_weight,
    config.symmetric_load_weight,
    config.force_regularization_weight,
    config.moment_regularization_weight,
    config.failure_ramp_rate,
    config.failure_timeout};
  if (!std::all_of(positive_values.begin(), positive_values.end(), [](const double value) {
      return std::isfinite(value) && value > 0.0;
    }) ||
    !std::isfinite(config.module_roll_kd) || config.module_roll_kd < 0.0 ||
    !std::isfinite(config.wrench_rate_weight) || config.wrench_rate_weight < 0.0)
  {
    throw std::runtime_error(
            "AnkleDynamicsQP YAML contains an invalid gain, weight, or timing value");
  }

  return loaded;
}

pinocchio::Model AnkleDynamicsQP::buildCombinedModel(const std::string & robot_urdf)
{
  if (robot_urdf.empty()) {
    throw std::invalid_argument("AnkleDynamicsQP combined robot URDF must not be empty");
  }

  pinocchio::Model model;
  pinocchio::urdf::buildModelFromXML(
    robot_urdf, pinocchio::JointModelFreeFlyer(), "root_joint", model);
  if (model.nq <= 7 || model.nv <= 6) {
    throw std::runtime_error("AnkleDynamicsQP combined Pinocchio model has no actuated joints");
  }
  return model;
}

void AnkleDynamicsQP::initializeModelMappings()
{
  const auto backend_names = robot_backend_.getJointNames();
  joint_mappings_.clear();
  joint_mappings_.reserve(backend_names.size());
  for (std::size_t backend_index = 0; backend_index < backend_names.size(); ++backend_index) {
    const auto & name = backend_names[backend_index];
    if (!model_.existJointName(name)) {
      throw std::invalid_argument(
              "Combined Pinocchio model is missing backend joint: " + name);
    }
    const auto joint_id = model_.getJointId(name);
    const auto & joint = model_.joints[joint_id];
    if (joint.nv() != 1 || (joint.nq() != 1 && joint.nq() != 2)) {
      throw std::invalid_argument(
              "Unsupported Pinocchio joint representation for backend joint: " + name);
    }
    joint_mappings_.push_back(
      JointMapping{
        backend_index,
        joint_id,
        joint.idx_q(),
        joint.idx_v(),
        joint.nq(),
        joint.nv()});
  }

  const auto require_frame = [this](const std::string & name) {
      if (!model_.existFrame(name)) {
        throw std::invalid_argument("Combined Pinocchio model is missing frame: " + name);
      }
      return model_.getFrameId(name);
    };
  const auto require_joint = [this](const std::string & name) {
      if (!model_.existJointName(name)) {
        throw std::invalid_argument("Combined Pinocchio model is missing joint: " + name);
      }
      return model_.getJointId(name);
    };

  left_load_frame_ = require_frame("left_ulh_attach_link");
  right_load_frame_ = require_frame("right_ulh_attach_link");
  left_front_wheel_frame_ = require_frame("left_F_wheel_link");
  left_rear_wheel_frame_ = require_frame("left_R_wheel_link");
  right_front_wheel_frame_ = require_frame("right_F_wheel_link");
  right_rear_wheel_frame_ = require_frame("right_R_wheel_link");
  left_hip_roll_joint_ = require_joint("left_hip_roll_joint");
  right_hip_roll_joint_ = require_joint("right_hip_roll_joint");
  left_ankle_roll_joint_ = require_joint("left_ankle_roll_joint");
  right_ankle_roll_joint_ = require_joint("right_ankle_roll_joint");
}

void AnkleDynamicsQP::start()
{
  if (running_.load()) {
    return;
  }
  if (worker_.joinable()) {
    worker_.join();
  }

  {
    std::lock_guard<std::mutex> lock(worker_exception_mutex_);
    worker_exception_ = nullptr;
  }
  {
    std::lock_guard<std::mutex> lock(result_mutex_);
    last_result_ = {};
    have_result_ = false;
  }
  qp_->cleanup();
  qp_initialized_ = false;
  previous_wrench_.setZero();
  have_previous_wrench_ = false;
  consecutive_failure_duration_ = 0.0;
  std::fill(last_published_torques_.begin(), last_published_torques_.end(), 0.0);

  stop_requested_.store(false);
  running_.store(true);
  try {
    worker_ = std::thread(&AnkleDynamicsQP::controllerLoop, this);
  } catch (...) {
    running_.store(false);
    throw;
  }
}

void AnkleDynamicsQP::stop()
{
  stop_requested_.store(true);
  if (worker_.joinable()) {
    worker_.join();
  }
  running_.store(false);
  publishZeroTorques();
}

bool AnkleDynamicsQP::isRunning() const noexcept
{
  return running_.load();
}

void AnkleDynamicsQP::rethrowWorkerException() const
{
  std::lock_guard<std::mutex> lock(worker_exception_mutex_);
  if (worker_exception_ != nullptr) {
    std::rethrow_exception(worker_exception_);
  }
}

bool AnkleDynamicsQP::getLastResult(Result & result) const
{
  std::lock_guard<std::mutex> lock(result_mutex_);
  if (!have_result_) {
    return false;
  }
  result = last_result_;
  return true;
}

void AnkleDynamicsQP::updateModelState(
  const JointStates & joint_states,
  const BaseState & base_state)
{
  if (joint_states.observation_timestamp != base_state.observation_timestamp) {
    throw std::runtime_error("AnkleDynamicsQP received mismatched state timestamps");
  }
  if (joint_states.joint_position.size() != joint_mappings_.size() ||
    joint_states.joint_velocity.size() != joint_mappings_.size() ||
    joint_states.joint_torque_estimate.size() != joint_mappings_.size())
  {
    throw std::runtime_error("AnkleDynamicsQP received an invalid joint-state schema");
  }

  model_state_.q = pinocchio::neutral(model_);
  model_state_.v.setZero();
  model_state_.a.setZero();

  const Eigen::Vector3d base_position(
    base_state.position[0], base_state.position[1], base_state.position[2]);
  Eigen::Quaterniond base_orientation(
    base_state.orientation[0],
    base_state.orientation[1],
    base_state.orientation[2],
    base_state.orientation[3]);
  if (base_orientation.norm() <= std::numeric_limits<double>::epsilon()) {
    throw std::runtime_error("AnkleDynamicsQP received a zero-norm base quaternion");
  }
  base_orientation.normalize();

  model_state_.q.segment<3>(0) = base_position;
  model_state_.q.segment<4>(3) <<
    base_orientation.x(), base_orientation.y(), base_orientation.z(), base_orientation.w();
  const Eigen::Vector3d linear_velocity_world(
    base_state.linear_velocity[0],
    base_state.linear_velocity[1],
    base_state.linear_velocity[2]);
  model_state_.v.segment<3>(0) =
    base_orientation.toRotationMatrix().transpose() * linear_velocity_world;
  model_state_.v.segment<3>(3) <<
    base_state.angular_velocity[0],
    base_state.angular_velocity[1],
    base_state.angular_velocity[2];

  for (const auto & mapping : joint_mappings_) {
    const double position = joint_states.joint_position[mapping.backend_index];
    const double velocity = joint_states.joint_velocity[mapping.backend_index];
    if (mapping.nq == 1) {
      model_state_.q[mapping.q_index] = position;
    } else {
      model_state_.q[mapping.q_index] = std::cos(position);
      model_state_.q[mapping.q_index + 1] = std::sin(position);
    }
    model_state_.v[mapping.v_index] = velocity;
  }

  pinocchio::forwardKinematics(
    model_, data_, model_state_.q, model_state_.v, model_state_.a);
  pinocchio::updateFramePlacements(model_, data_);
  pinocchio::computeJointJacobians(model_, data_, model_state_.q);
  pinocchio::centerOfMass(
    model_, data_, model_state_.q, model_state_.v, model_state_.a, false);
  pinocchio::crba(model_, data_, model_state_.q, pinocchio::Convention::WORLD);
  data_.M.triangularView<Eigen::StrictlyLower>() =
    data_.M.transpose().triangularView<Eigen::StrictlyLower>();
  pinocchio::rnea(
    model_, data_, model_state_.q, model_state_.v, model_state_.a);
}

double AnkleDynamicsQP::frameRoll(const pinocchio::SE3 & placement)
{
  const auto & rotation = placement.rotation();
  return std::atan2(rotation(2, 1), rotation(2, 2));
}

void AnkleDynamicsQP::addLeastSquaresCost(
  const Eigen::Matrix<double, Eigen::Dynamic, 6> & a,
  const Eigen::VectorXd & b,
  const double weight,
  QPWorkspace & workspace)
{
  if (weight <= 0.0 || a.rows() == 0) {
    return;
  }
  workspace.h.noalias() += 2.0 * weight * a.transpose() * a;
  workspace.g.noalias() -= 2.0 * weight * a.transpose() * b;
}

AnkleDynamicsQP::QPWorkspace AnkleDynamicsQP::buildQPWorkspace(const double dt) const
{
  QPWorkspace workspace;

  const auto & left_load = data_.oMf[left_load_frame_];
  const auto & right_load = data_.oMf[right_load_frame_];
  const Eigen::Vector3d left_contact =
    0.5 * (
    data_.oMf[left_front_wheel_frame_].translation() +
    data_.oMf[left_rear_wheel_frame_].translation()) -
    Eigen::Vector3d(0.0, 0.0, config_.wheel_radius);
  const Eigen::Vector3d right_contact =
    0.5 * (
    data_.oMf[right_front_wheel_frame_].translation() +
    data_.oMf[right_rear_wheel_frame_].translation()) -
    Eigen::Vector3d(0.0, 0.0, config_.wheel_radius);
  const Eigen::Vector3d left_contact_to_load =
    left_load.translation() - left_contact;
  const Eigen::Vector3d right_contact_to_load =
    right_load.translation() - right_contact;

  const auto left_velocity =
    pinocchio::getFrameVelocity(
    model_, data_, left_load_frame_, pinocchio::LOCAL_WORLD_ALIGNED);
  const auto right_velocity =
    pinocchio::getFrameVelocity(
    model_, data_, right_load_frame_, pinocchio::LOCAL_WORLD_ALIGNED);
  const double left_roll = frameRoll(left_load);
  const double right_roll = frameRoll(right_load);
  const double left_roll_acceleration =
    -config_.module_roll_kp * left_roll -
    config_.module_roll_kd * left_velocity.angular().x();
  const double right_roll_acceleration =
    -config_.module_roll_kp * right_roll -
    config_.module_roll_kd * right_velocity.angular().x();

  // W_i is the reaction wrench applied by the lower module onto G1.
  // The lower module therefore receives the equal-and-opposite wrench -W_i.
  Eigen::Matrix<double, Eigen::Dynamic, 6> module_a(2, 6);
  module_a.setZero();
  module_a(0, kLeftFy) = left_contact_to_load.z();
  module_a(0, kLeftFz) = -left_contact_to_load.y();
  module_a(0, kLeftMx) = -1.0;
  module_a(1, kRightFy) = right_contact_to_load.z();
  module_a(1, kRightFz) = -right_contact_to_load.y();
  module_a(1, kRightMx) = -1.0;
  Eigen::Vector2d module_target;
  const int left_ankle_v = model_.joints[left_ankle_roll_joint_].idx_v();
  const int right_ankle_v = model_.joints[right_ankle_roll_joint_].idx_v();
  module_target <<
    data_.M(left_ankle_v, left_ankle_v) * left_roll_acceleration +
    data_.nle[left_ankle_v],
    data_.M(right_ankle_v, right_ankle_v) * right_roll_acceleration +
    data_.nle[right_ankle_v];
  addLeastSquaresCost(
    module_a, module_target, config_.module_roll_weight, workspace);

  Eigen::Matrix<double, Eigen::Dynamic, 6> lateral_a(1, 6);
  lateral_a.setZero();
  lateral_a(0, kLeftFy) = 1.0;
  lateral_a(0, kRightFy) = 1.0;
  addLeastSquaresCost(
    lateral_a, Eigen::VectorXd::Zero(1), config_.g1_lateral_weight, workspace);

  Eigen::Matrix<double, Eigen::Dynamic, 6> vertical_a(1, 6);
  vertical_a.setZero();
  vertical_a(0, kLeftFz) = 1.0;
  vertical_a(0, kRightFz) = 1.0;
  Eigen::VectorXd vertical_target(1);
  vertical_target[0] = config_.g1_mass * config_.gravity;
  addLeastSquaresCost(
    vertical_a, vertical_target, config_.g1_vertical_weight, workspace);

  Eigen::Quaterniond base_orientation(
    model_state_.q[6],
    model_state_.q[3],
    model_state_.q[4],
    model_state_.q[5]);
  base_orientation.normalize();
  const Eigen::Vector3d g1_com =
    model_state_.q.head<3>() +
    base_orientation.toRotationMatrix() * config_.g1_com_base;
  const Eigen::Vector3d left_com_to_load = left_load.translation() - g1_com;
  const Eigen::Vector3d right_com_to_load = right_load.translation() - g1_com;

  Eigen::Matrix<double, Eigen::Dynamic, 6> g1_roll_a(1, 6);
  g1_roll_a.setZero();
  g1_roll_a(0, kLeftFy) = -left_com_to_load.z();
  g1_roll_a(0, kLeftFz) = left_com_to_load.y();
  g1_roll_a(0, kLeftMx) = 1.0;
  g1_roll_a(0, kRightFy) = -right_com_to_load.z();
  g1_roll_a(0, kRightFz) = right_com_to_load.y();
  g1_roll_a(0, kRightMx) = 1.0;
  addLeastSquaresCost(
    g1_roll_a, Eigen::VectorXd::Zero(1), config_.g1_roll_weight, workspace);

  Eigen::Matrix<double, Eigen::Dynamic, 6> symmetry_a(1, 6);
  symmetry_a.setZero();
  symmetry_a(0, kLeftFz) = 1.0;
  symmetry_a(0, kRightFz) = -1.0;
  addLeastSquaresCost(
    symmetry_a, Eigen::VectorXd::Zero(1), config_.symmetric_load_weight, workspace);

  for (const int index : {kLeftFy, kLeftFz, kRightFy, kRightFz}) {
    workspace.h(index, index) +=
      2.0 * std::max(config_.force_regularization_weight, kMinimumHessianDiagonal);
  }
  for (const int index : {kLeftMx, kRightMx}) {
    workspace.h(index, index) +=
      2.0 * std::max(config_.moment_regularization_weight, kMinimumHessianDiagonal);
  }
  if (have_previous_wrench_ && config_.wrench_rate_weight > 0.0) {
    const double scaled_weight =
      config_.wrench_rate_weight * config_.nominal_dt / std::max(dt, config_.nominal_dt);
    workspace.h.diagonal().array() += 2.0 * scaled_weight;
    workspace.g.noalias() -= 2.0 * scaled_weight * previous_wrench_;
  }

  workspace.inequality_lower.setConstant(-std::numeric_limits<double>::infinity());
  workspace.inequality_upper.setConstant(std::numeric_limits<double>::infinity());
  int row = 0;
  for (const std::array<int, 3> indices :
    {std::array<int, 3>{kLeftFy, kLeftFz, kLeftMx},
      std::array<int, 3>{kRightFy, kRightFz, kRightMx}})
  {
    workspace.inequality_matrix(row, indices[0]) = 1.0;
    workspace.inequality_matrix(row, indices[1]) = -config_.friction_mu;
    workspace.inequality_upper[row++] = 0.0;
    workspace.inequality_matrix(row, indices[0]) = -1.0;
    workspace.inequality_matrix(row, indices[1]) = -config_.friction_mu;
    workspace.inequality_upper[row++] = 0.0;
    workspace.inequality_matrix(row, indices[1]) = 1.0;
    workspace.inequality_lower[row] = config_.min_normal_force;
    workspace.inequality_upper[row++] = config_.max_normal_force;
    workspace.inequality_matrix(row, indices[2]) = 1.0;
    workspace.inequality_lower[row] = -config_.max_roll_moment;
    workspace.inequality_upper[row++] = config_.max_roll_moment;
  }

  return workspace;
}

void AnkleDynamicsQP::realizeHipRollTorques(
  const Eigen::Matrix<double, 6, 1> & solution,
  Result & result)
{
  Eigen::Matrix<double, 6, Eigen::Dynamic> left_jacobian(6, model_.nv);
  Eigen::Matrix<double, 6, Eigen::Dynamic> right_jacobian(6, model_.nv);
  left_jacobian.setZero();
  right_jacobian.setZero();
  pinocchio::getFrameJacobian(
    model_, data_, left_load_frame_, pinocchio::LOCAL_WORLD_ALIGNED, left_jacobian);
  pinocchio::getFrameJacobian(
    model_, data_, right_load_frame_, pinocchio::LOCAL_WORLD_ALIGNED, right_jacobian);

  Eigen::Matrix<double, 6, 1> left_wrench =
    Eigen::Matrix<double, 6, 1>::Zero();
  Eigen::Matrix<double, 6, 1> right_wrench =
    Eigen::Matrix<double, 6, 1>::Zero();
  left_wrench[0] = solution[kLeftMx];
  left_wrench[4] = solution[kLeftFy];
  left_wrench[5] = solution[kLeftFz];
  right_wrench[0] = solution[kRightMx];
  right_wrench[4] = solution[kRightFy];
  right_wrench[5] = solution[kRightFz];

  // W_i acts externally on G1, so M(q)qdd + h(q,v) =
  // tau + sum(J_i^T W_i). For qdd=0, tau = h - sum(J_i^T W_i).
  const Eigen::VectorXd generalized_torque =
    data_.nle -
    left_jacobian.transpose() * left_wrench -
    right_jacobian.transpose() * right_wrench;
  result.left_hip_roll_feedforward =
    config_.hip_feedforward_coefficient *
    generalized_torque[model_.joints[left_hip_roll_joint_].idx_v()];
  result.right_hip_roll_feedforward =
    config_.hip_feedforward_coefficient *
    generalized_torque[model_.joints[right_hip_roll_joint_].idx_v()];
  result.left_ankle_roll_feedforward =
    -config_.ankle_feedforward_coefficient *
    config_.left_ankle_moment_sign * solution[kLeftMx];
  result.right_ankle_roll_feedforward =
    -config_.ankle_feedforward_coefficient *
    config_.right_ankle_moment_sign * solution[kRightMx];
}

AnkleDynamicsQP::Result AnkleDynamicsQP::solveCycle(
  const JointStates & joint_states,
  const BaseState & base_state,
  const double dt)
{
  updateModelState(joint_states, base_state);
  const auto workspace = buildQPWorkspace(dt);
  if (qp_initialized_) {
    qp_->update(
      workspace.h, workspace.g,
      proxsuite::nullopt, proxsuite::nullopt,
      workspace.inequality_matrix,
      workspace.inequality_lower,
      workspace.inequality_upper);
  } else {
    qp_->init(
      workspace.h, workspace.g,
      proxsuite::nullopt, proxsuite::nullopt,
      workspace.inequality_matrix,
      workspace.inequality_lower,
      workspace.inequality_upper);
    qp_initialized_ = true;
  }
  qp_->solve();

  const auto solver_status = qp_->results.info.status;
  if (!isSolved(solver_status) || !qp_->results.x.allFinite()) {
    throw std::runtime_error(
            "AnkleDynamicsQP ProxQP solve failed with status " +
            std::to_string(static_cast<int>(solver_status)));
  }

  const Eigen::Matrix<double, 6, 1> solution = qp_->results.x;
  Result result;
  result.observation_timestamp = joint_states.observation_timestamp;
  result.left_lateral_force = solution[kLeftFy];
  result.left_vertical_force = solution[kLeftFz];
  result.left_roll_moment = solution[kLeftMx];
  result.right_lateral_force = solution[kRightFy];
  result.right_vertical_force = solution[kRightFz];
  result.right_roll_moment = solution[kRightMx];
  result.left_module_roll = frameRoll(data_.oMf[left_load_frame_]);
  result.right_module_roll = frameRoll(data_.oMf[right_load_frame_]);
  result.status = std::to_string(static_cast<int>(solver_status));
  result.success = true;

  const Eigen::Matrix<double, 8, 1> constrained =
    workspace.inequality_matrix * solution;
  result.max_constraint_violation = 0.0;
  for (int row = 0; row < constrained.size(); ++row) {
    if (std::isfinite(workspace.inequality_lower[row])) {
      result.max_constraint_violation = std::max(
        result.max_constraint_violation,
        workspace.inequality_lower[row] - constrained[row]);
    }
    if (std::isfinite(workspace.inequality_upper[row])) {
      result.max_constraint_violation = std::max(
        result.max_constraint_violation,
        constrained[row] - workspace.inequality_upper[row]);
    }
  }

  realizeHipRollTorques(solution, result);
  previous_wrench_ = solution;
  have_previous_wrench_ = true;
  return result;
}

void AnkleDynamicsQP::publishResult(const Result & result)
{
  last_published_torques_ = {
    result.left_hip_roll_feedforward,
    result.right_hip_roll_feedforward,
    result.left_ankle_roll_feedforward,
    result.right_ankle_roll_feedforward};
  consecutive_failure_duration_ = 0.0;
  robot_backend_.setJointTorques(commanded_joint_names_, last_published_torques_);
  {
    std::lock_guard<std::mutex> lock(result_mutex_);
    last_result_ = result;
    have_result_ = true;
  }
}

void AnkleDynamicsQP::publishFailure(
  const double timestamp,
  const double dt,
  const std::string & reason)
{
  consecutive_failure_duration_ += std::max(dt, config_.nominal_dt);
  const double maximum_delta = config_.failure_ramp_rate * std::max(dt, config_.nominal_dt);
  if (consecutive_failure_duration_ >= config_.failure_timeout) {
    std::fill(last_published_torques_.begin(), last_published_torques_.end(), 0.0);
  } else {
    for (auto & torque : last_published_torques_) {
      torque = approachZero(torque, maximum_delta);
    }
  }
  robot_backend_.setJointTorques(commanded_joint_names_, last_published_torques_);

  Result result;
  result.observation_timestamp = timestamp;
  result.left_hip_roll_feedforward = last_published_torques_[0];
  result.right_hip_roll_feedforward = last_published_torques_[1];
  result.left_ankle_roll_feedforward = last_published_torques_[2];
  result.right_ankle_roll_feedforward = last_published_torques_[3];
  result.status = reason;
  {
    std::lock_guard<std::mutex> lock(result_mutex_);
    last_result_ = result;
    have_result_ = true;
  }
}

void AnkleDynamicsQP::publishZeroTorques() noexcept
{
  try {
    std::fill(last_published_torques_.begin(), last_published_torques_.end(), 0.0);
    robot_backend_.setJointTorques(commanded_joint_names_, last_published_torques_);
  } catch (...) {
  }
}

void AnkleDynamicsQP::controllerLoop()
{
  double previous_state_time = std::numeric_limits<double>::quiet_NaN();
  auto last_new_state_wall_time = std::chrono::steady_clock::now();
  auto next_wakeup = std::chrono::steady_clock::now();

  try {
    while (!stop_requested_.load()) {
      JointStates joint_states;
      BaseState base_state;
      if (robot_backend_.getRobotStates(joint_states, base_state)) {
        const double state_time = joint_states.observation_timestamp;
        const bool first_state = !std::isfinite(previous_state_time);
        const bool time_reset = !first_state && state_time < previous_state_time;
        if (first_state || time_reset || state_time > previous_state_time) {
          if (time_reset) {
            qp_->cleanup();
            qp_initialized_ = false;
            previous_wrench_.setZero();
            have_previous_wrench_ = false;
            consecutive_failure_duration_ = 0.0;
          }
          const double dt =
            first_state || time_reset ? config_.nominal_dt : state_time - previous_state_time;
          try {
            publishResult(solveCycle(joint_states, base_state, dt));
          } catch (const std::exception & error) {
            publishFailure(state_time, dt, error.what());
          }
          previous_state_time = state_time;
          last_new_state_wall_time = std::chrono::steady_clock::now();
        } else {
          const double stale_duration = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - last_new_state_wall_time).count();
          if (stale_duration > config_.failure_timeout) {
            publishFailure(state_time, config_.nominal_dt, "stale backend state");
          }
        }
      }

      next_wakeup += period_;
      const auto now = std::chrono::steady_clock::now();
      if (now > next_wakeup + period_) {
        next_wakeup = now;
      }
      std::this_thread::sleep_until(next_wakeup);
    }
  } catch (...) {
    {
      std::lock_guard<std::mutex> lock(worker_exception_mutex_);
      worker_exception_ = std::current_exception();
    }
    std::cerr << "AnkleDynamicsQP controller thread stopped after an exception" << std::endl;
  }
  publishZeroTorques();
  running_.store(false);
}

}  // namespace ulh_low_level_controller
