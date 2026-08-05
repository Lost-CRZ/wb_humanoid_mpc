#include "mujoco_simulator/mujoco_simulator.h"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <unordered_set>
#include <utility>

namespace ulh_low_level_controller
{

namespace
{

double readRequiredDouble(const YAML::Node & node, const std::string & key)
{
  if (!node[key]) {
    throw std::runtime_error("Missing required PD config key: " + key);
  }
  return node[key].as<double>();
}

std::string readRequiredString(const YAML::Node & node, const std::string & key)
{
  if (!node[key]) {
    throw std::runtime_error("Missing required PD config key: " + key);
  }
  return node[key].as<std::string>();
}

}  // namespace

MujocoSimulatorThread::MujocoSimulatorThread(
  const std::string & model_config_path,
  const std::string & pd_config_path,
  const std::string & monitor_config_path,
  rclcpp::Node::SharedPtr monitor_node,
  const double physics_rate_hz,
  const double pd_control_rate_hz,
  const double runtime_rate_scale,
  const bool initialize_qpos_from_pd_defaults)
: RobotBackEndInterface(monitor_config_path, std::move(monitor_node)),
  physics_rate_hz_(physics_rate_hz),
  pd_control_rate_hz_(pd_control_rate_hz),
  runtime_rate_scale_(runtime_rate_scale),
  initialize_qpos_from_pd_defaults_(initialize_qpos_from_pd_defaults)
{
  if (!std::isfinite(physics_rate_hz_) || physics_rate_hz_ <= 0.0) {
    throw std::invalid_argument("MuJoCo simulation rate must be positive and finite");
  }
  if (!std::isfinite(pd_control_rate_hz_) || pd_control_rate_hz_ <= 0.0) {
    throw std::invalid_argument("MuJoCo PD control rate must be positive and finite");
  }
  if (pd_control_rate_hz_ > physics_rate_hz_) {
    throw std::invalid_argument("MuJoCo PD control rate must not exceed the physics rate");
  }
  if (!std::isfinite(runtime_rate_scale_) ||
    runtime_rate_scale_ <= 0.0 || runtime_rate_scale_ > 1.0)
  {
    throw std::invalid_argument(
            "MuJoCo runtime rate scale must be in the interval (0, 1]");
  }

  physics_period_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(1.0 / (physics_rate_hz_ * runtime_rate_scale_)));
  if (physics_period_.count() <= 0) {
    throw std::invalid_argument("MuJoCo simulation period is below clock resolution");
  }
  command_update_period_s_ = 1.0 / pd_control_rate_hz_;

  try {
    loadModel(model_config_path);
    model_->opt.timestep = 1.0 / physics_rate_hz_;
    discoverJoints();
    discoverFloatingBase();
    loadPdConfig(pd_config_path);
    mj_resetData(model_, data_);
    if (initialize_qpos_from_pd_defaults_) {
      initializeQposFromPdDefaults();
    }
    mj_forward(model_, data_);
    initializeBuffers();
  } catch (...) {
    if (data_ != nullptr) {
      mj_deleteData(data_);
      data_ = nullptr;
    }
    if (model_ != nullptr) {
      mj_deleteModel(model_);
      model_ = nullptr;
    }
    throw;
  }
}

MujocoSimulatorThread::~MujocoSimulatorThread()
{
  stop();
  if (data_ != nullptr) {
    mj_deleteData(data_);
  }
  if (model_ != nullptr) {
    mj_deleteModel(model_);
  }
}

void MujocoSimulatorThread::start()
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
  stop_requested_.store(false);
  running_.store(true);
  try {
    worker_ = std::thread(&MujocoSimulatorThread::simulationLoop, this);
    startMonitorThread();
  } catch (...) {
    stop_requested_.store(true);
    if (worker_.joinable()) {
      worker_.join();
    }
    running_.store(false);
    throw;
  }
}

void MujocoSimulatorThread::stop()
{
  stopMonitorThread();
  stop_requested_.store(true);
  if (worker_.joinable()) {
    worker_.join();
  }
  running_.store(false);
}

bool MujocoSimulatorThread::isRunning() const noexcept
{
  return running_.load();
}

void MujocoSimulatorThread::rethrowWorkerException() const
{
  rethrowMonitorException();
  std::lock_guard<std::mutex> lock(worker_exception_mutex_);
  if (worker_exception_ != nullptr) {
    std::rethrow_exception(worker_exception_);
  }
}

void MujocoSimulatorThread::loadModel(const std::string & model_config_path)
{
  char error[1024] = {};
  model_ = mj_loadXML(model_config_path.c_str(), nullptr, error, sizeof(error));
  if (model_ == nullptr) {
    throw std::runtime_error(
            "Failed to load MuJoCo XML '" + model_config_path + "': " + error);
  }

  data_ = mj_makeData(model_);
  if (data_ == nullptr) {
    throw std::runtime_error("Failed to allocate MuJoCo data");
  }
}

void MujocoSimulatorThread::discoverJoints()
{
  joints_.clear();
  joint_index_by_name_.clear();

  for (int joint_id = 0; joint_id < model_->njnt; ++joint_id) {
    const auto joint_type = model_->jnt_type[joint_id];
    if (joint_type != mjJNT_HINGE && joint_type != mjJNT_SLIDE) {
      continue;
    }

    const char * joint_name = mj_id2name(model_, mjOBJ_JOINT, joint_id);
    if (joint_name == nullptr || std::strlen(joint_name) == 0U) {
      throw std::runtime_error("MuJoCo model contains an unnamed movable joint");
    }

    const std::string name(joint_name);
    if (joint_index_by_name_.find(name) != joint_index_by_name_.end()) {
      throw std::runtime_error("MuJoCo model contains duplicate joint name: " + name);
    }

    const auto index = joints_.size();
    joints_.push_back(
      JointHandle{
        name,
        joint_id,
        model_->jnt_qposadr[joint_id],
        model_->jnt_dofadr[joint_id]});
    joint_index_by_name_.emplace(name, index);
  }

  if (joints_.empty()) {
    throw std::runtime_error("MuJoCo model contains no named hinge or slide joints");
  }
}

void MujocoSimulatorThread::discoverFloatingBase()
{
  for (int joint_id = 0; joint_id < model_->njnt; ++joint_id) {
    if (model_->jnt_type[joint_id] != mjJNT_FREE) {
      continue;
    }
    if (floating_joint_id_ >= 0) {
      throw std::runtime_error("Stage-one backend supports exactly one floating-base joint");
    }
    floating_joint_id_ = joint_id;
    base_body_id_ = model_->jnt_bodyid[joint_id];
  }

  if (floating_joint_id_ < 0 || base_body_id_ < 0) {
    throw std::runtime_error("MuJoCo model does not contain a floating-base joint");
  }
}

void MujocoSimulatorThread::loadPdConfig(const std::string & pd_config_path)
{
  pd_params_.assign(joints_.size(), JointPdParams{});
  for (std::size_t index = 0; index < joints_.size(); ++index) {
    const int joint_id = joints_[index].joint_id;
    if (model_->jnt_actfrclimited[joint_id] != 0) {
      const double lower = model_->jnt_actfrcrange[2 * joint_id];
      const double upper = model_->jnt_actfrcrange[2 * joint_id + 1];
      pd_params_[index].effort_limit = std::max(std::abs(lower), std::abs(upper));
    }
  }

  const auto root = YAML::LoadFile(pd_config_path);
  const auto controller = root["low_level_controller"];
  if (!controller) {
    throw std::runtime_error("PD config must contain low_level_controller root");
  }

  const std::array<std::string, 3> group_names{
    "upper_joints", "lower_steering_joints", "lower_drive_joints"};
  std::unordered_set<std::string> configured_joints;
  for (const auto & group_name : group_names) {
    const auto group = controller[group_name];
    if (!group) {
      continue;
    }
    if (!group.IsSequence()) {
      throw std::runtime_error("PD config group must be a sequence: " + group_name);
    }

    for (const auto & entry : group) {
      const auto joint_name = readRequiredString(entry, "joint_name");
      const auto joint = joint_index_by_name_.find(joint_name);
      if (joint == joint_index_by_name_.end()) {
        throw std::runtime_error(
                "PD config references a joint absent from MuJoCo XML: " + joint_name);
      }
      if (!configured_joints.insert(joint_name).second) {
        throw std::runtime_error("Duplicate joint in PD config: " + joint_name);
      }

      auto & params = pd_params_[joint->second];
      params.kp = readRequiredDouble(entry, "kp");
      params.kd = readRequiredDouble(entry, "kd");
      params.default_position = readRequiredDouble(entry, "default");
      if (entry["effort_limit"]) {
        params.effort_limit = entry["effort_limit"].as<double>();
      }
      if (!std::isfinite(params.kp) || !std::isfinite(params.kd) ||
        !std::isfinite(params.default_position) ||
        params.kp < 0.0 || params.kd < 0.0 ||
        std::isnan(params.effort_limit) || params.effort_limit <= 0.0)
      {
        throw std::runtime_error("Invalid PD parameters for joint: " + joint_name);
      }
    }
  }
}

void MujocoSimulatorThread::initializeQposFromPdDefaults()
{
  double max_abs_delta = 0.0;
  std::string worst_joint;
  for (std::size_t index = 0; index < joints_.size(); ++index) {
    const JointHandle & joint = joints_[index];
    if (joint.qpos_address < 0 || joint.qpos_address >= model_->nq) {
      continue;
    }
    const double current_position = data_->qpos[joint.qpos_address];
    const double default_position = pd_params_[index].default_position;
    const double abs_delta = std::abs(default_position - current_position);
    if (abs_delta > max_abs_delta) {
      max_abs_delta = abs_delta;
      worst_joint = joint.name;
    }
    data_->qpos[joint.qpos_address] = default_position;
  }
  std::fill(data_->qvel, data_->qvel + model_->nv, 0.0);

  std::cerr << "[MujocoSimulatorThread] initialized qpos from PD defaults: joints="
            << joints_.size() << " max_abs_delta=" << max_abs_delta;
  if (!worst_joint.empty()) {
    std::cerr << " worst_joint=" << worst_joint;
  }
  std::cerr << std::endl;
}

void MujocoSimulatorThread::initializeBuffers()
{
  held_control_torque_.assign(joints_.size(), 0.0);

  JointStates joint_states;
  joint_states.joint_names.reserve(joints_.size());
  joint_states.joint_position.resize(joints_.size());
  joint_states.joint_velocity.resize(joints_.size());
  joint_states.joint_torque_estimate.resize(joints_.size());
  for (const auto & joint : joints_) {
    joint_states.joint_names.push_back(joint.name);
  }
  fillJointStates(joint_states);

  BaseState base_state;
  fillBaseState(base_state);

  JointCmd default_command;
  default_command.joint_names = joint_states.joint_names;
  default_command.joint_position.resize(joints_.size(), 0.0);
  default_command.joint_velocity.resize(joints_.size(), 0.0);
  default_command.joint_torque.resize(joints_.size(), 0.0);
  for (std::size_t index = 0; index < joints_.size(); ++index) {
    default_command.joint_position[index] = pd_params_[index].default_position;
  }

  initializeStateBuffers(
    std::move(joint_states), std::move(base_state), std::move(default_command));
}

void MujocoSimulatorThread::simulationLoop()
{
  JointCmd command = getDefaultJointCmd();
  JointStates joint_states = getJointStates();
  BaseState base_state = getBaseState();
  auto next_wakeup = std::chrono::steady_clock::now();
  double next_command_update_time = data_->time;

  try {
    while (!stop_requested_.load()) {
      constexpr double kScheduleTolerance = 1.0e-12;
      const bool update_command =
        data_->time + kScheduleTolerance >= next_command_update_time;
      if (update_command) {
        do {
          next_command_update_time += command_update_period_s_;
        } while (next_command_update_time <= data_->time + kScheduleTolerance);
      }
      simulationStep(command, joint_states, base_state, update_command);

      next_wakeup += physics_period_;
      const auto now = std::chrono::steady_clock::now();
      if (now > next_wakeup + physics_period_) {
        next_wakeup = now;
      }
      std::this_thread::sleep_until(next_wakeup);
    }
  } catch (...) {
    {
      std::lock_guard<std::mutex> lock(worker_exception_mutex_);
      worker_exception_ = std::current_exception();
    }
    std::cerr << "MuJoCo simulator thread stopped after an exception" << std::endl;
  }
  running_.store(false);
}

void MujocoSimulatorThread::simulationStep(
  JointCmd & command,
  JointStates & joint_states,
  BaseState & base_state,
  const bool update_command)
{
  if (update_command) {
    copyJointCmd(command);
  }
  updateControlTorque(command);

  std::fill(data_->qfrc_applied, data_->qfrc_applied + model_->nv, 0.0);
  for (std::size_t index = 0; index < joints_.size(); ++index) {
    data_->qfrc_applied[joints_[index].dof_address] = held_control_torque_[index];
  }

  mj_step(model_, data_);
  fillJointStates(joint_states);
  fillBaseState(base_state);
  publishRobotStates(joint_states, base_state);
}

void MujocoSimulatorThread::updateControlTorque(const JointCmd & command)
{
  for (std::size_t index = 0; index < joints_.size(); ++index) {
    const auto & joint = joints_[index];
    const auto & pd = pd_params_[index];
    const double position = data_->qpos[joint.qpos_address];
    const double velocity = data_->qvel[joint.dof_address];
    double torque =
      pd.kp * (command.joint_position[index] - position) +
      pd.kd * (command.joint_velocity[index] - velocity) +
      command.joint_torque[index];
    torque = std::clamp(torque, -pd.effort_limit, pd.effort_limit);
    held_control_torque_[index] = torque;
  }
}

void MujocoSimulatorThread::fillJointStates(JointStates & joint_states) const
{
  joint_states.observation_timestamp = data_->time;
  for (std::size_t index = 0; index < joints_.size(); ++index) {
    joint_states.joint_position[index] = data_->qpos[joints_[index].qpos_address];
    joint_states.joint_velocity[index] = data_->qvel[joints_[index].dof_address];
    joint_states.joint_torque_estimate[index] = held_control_torque_[index];
  }
}

void MujocoSimulatorThread::fillBaseState(BaseState & base_state) const
{
  base_state.observation_timestamp = data_->time;
  const mjtNum * position = data_->xpos + 3 * base_body_id_;
  const mjtNum * orientation = data_->xquat + 4 * base_body_id_;
  for (std::size_t index = 0; index < 3; ++index) {
    base_state.position[index] = position[index];
  }
  for (std::size_t index = 0; index < 4; ++index) {
    base_state.orientation[index] = orientation[index];
  }

  std::array<mjtNum, 6> world_velocity{};
  mj_objectVelocity(
    model_, data_, mjOBJ_BODY, base_body_id_, world_velocity.data(), 0);
  base_state.linear_velocity = {
    world_velocity[3], world_velocity[4], world_velocity[5]};
  base_state.angular_velocity = rotateWorldToLocal(
    data_->xmat + 9 * base_body_id_, world_velocity.data());
}

std::array<double, 3> MujocoSimulatorThread::rotateWorldToLocal(
  const mjtNum * rotation_local_to_world,
  const mjtNum * vector_world)
{
  return {
    rotation_local_to_world[0] * vector_world[0] +
    rotation_local_to_world[3] * vector_world[1] +
    rotation_local_to_world[6] * vector_world[2],
    rotation_local_to_world[1] * vector_world[0] +
    rotation_local_to_world[4] * vector_world[1] +
    rotation_local_to_world[7] * vector_world[2],
    rotation_local_to_world[2] * vector_world[0] +
    rotation_local_to_world[5] * vector_world[1] +
    rotation_local_to_world[8] * vector_world[2]};
}

}  // namespace ulh_low_level_controller
