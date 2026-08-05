#include "interface/robotBackEndInterface.h"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <unordered_set>
#include <utility>

namespace ulh_low_level_controller
{

namespace
{

bool allFinite(const std::vector<double> & values)
{
  return std::all_of(values.begin(), values.end(), [](const double value) {
    return std::isfinite(value);
  });
}

template<std::size_t Size>
bool allFinite(const std::array<double, Size> & values)
{
  return std::all_of(values.begin(), values.end(), [](const double value) {
    return std::isfinite(value);
  });
}

}  // namespace

RobotBackEndInterface::RobotBackEndInterface(
  const std::string & monitor_config_path,
  rclcpp::Node::SharedPtr monitor_node)
: monitor_config_(loadMonitorConfig(monitor_config_path)),
  monitor_node_(std::move(monitor_node))
{
  if (!monitor_config_.enabled) {
    return;
  }
  if (!monitor_node_) {
    throw std::invalid_argument(
            "Robot backend monitor requires a valid ROS 2 node");
  }

  monitor_period_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(1.0 / monitor_config_.publish_rate_hz));
  if (monitor_period_.count() <= 0) {
    throw std::invalid_argument("Robot backend monitor period is below clock resolution");
  }

  const auto qos = rclcpp::QoS(rclcpp::KeepLast(monitor_config_.qos_depth)).best_effort();
  monitor_joint_states_publisher_ =
    monitor_node_->create_publisher<sensor_msgs::msg::JointState>(
    monitor_config_.joint_states_topic, qos);
  monitor_joint_commands_publisher_ =
    monitor_node_->create_publisher<sensor_msgs::msg::JointState>(
    monitor_config_.joint_commands_topic, qos);
}

RobotBackEndInterface::~RobotBackEndInterface()
{
  stopMonitorThread();
}

RobotBackEndInterface::MonitorConfig RobotBackEndInterface::loadMonitorConfig(
  const std::string & monitor_config_path)
{
  if (monitor_config_path.empty()) {
    throw std::invalid_argument("Robot backend monitor config path must not be empty");
  }
  const auto root = YAML::LoadFile(monitor_config_path);
  const auto node = root["robot_backend_monitor"];
  if (!node) {
    throw std::runtime_error(
            "Monitor YAML must contain robot_backend_monitor root");
  }

  MonitorConfig config;
  config.enabled = node["enabled"] ? node["enabled"].as<bool>() : config.enabled;
  config.publish_rate_hz =
    node["publish_rate_hz"] ?
    node["publish_rate_hz"].as<double>() : config.publish_rate_hz;
  config.qos_depth =
    node["qos_depth"] ? node["qos_depth"].as<std::size_t>() : config.qos_depth;
  config.joint_states_topic =
    node["joint_states_topic"] ?
    node["joint_states_topic"].as<std::string>() : config.joint_states_topic;
  config.joint_commands_topic =
    node["joint_commands_topic"] ?
    node["joint_commands_topic"].as<std::string>() : config.joint_commands_topic;

  if (config.enabled &&
    (!std::isfinite(config.publish_rate_hz) || config.publish_rate_hz <= 0.0 ||
    config.qos_depth == 0U || config.joint_states_topic.empty() ||
    config.joint_commands_topic.empty()))
  {
    throw std::runtime_error("Robot backend monitor YAML contains an invalid value");
  }
  return config;
}

sensor_msgs::msg::JointState RobotBackEndInterface::jointStateMessage(
  const JointStates & state)
{
  sensor_msgs::msg::JointState message;
  message.header.stamp = rclcpp::Time(
    static_cast<int64_t>(std::llround(state.observation_timestamp * 1.0e9)),
    RCL_ROS_TIME);
  message.name = state.joint_names;
  message.position = state.joint_position;
  message.velocity = state.joint_velocity;
  message.effort = state.joint_torque_estimate;
  return message;
}

sensor_msgs::msg::JointState RobotBackEndInterface::jointCommandMessage(
  const JointCmd & command,
  const double observation_timestamp)
{
  sensor_msgs::msg::JointState message;
  message.header.stamp = rclcpp::Time(
    static_cast<int64_t>(std::llround(observation_timestamp * 1.0e9)),
    RCL_ROS_TIME);
  message.name = command.joint_names;
  message.position = command.joint_position;
  message.velocity = command.joint_velocity;
  message.effort = command.joint_torque;
  return message;
}

void RobotBackEndInterface::startMonitorThread()
{
  if (!monitor_config_.enabled || monitor_running_.load()) {
    return;
  }
  if (monitor_worker_.joinable()) {
    monitor_worker_.join();
  }
  if (!buffers_initialized_) {
    throw std::logic_error(
            "Robot backend monitor cannot start before state buffers are initialized");
  }

  {
    std::lock_guard<std::mutex> lock(monitor_exception_mutex_);
    monitor_exception_ = nullptr;
  }
  monitor_stop_requested_.store(false);
  monitor_running_.store(true);
  try {
    monitor_worker_ = std::thread(&RobotBackEndInterface::monitorLoop, this);
  } catch (...) {
    monitor_running_.store(false);
    throw;
  }
  RCLCPP_INFO(
    monitor_node_->get_logger(),
    "Robot backend monitor thread initialized at %.1f Hz: states='%s' commands='%s'",
    monitor_config_.publish_rate_hz,
    monitor_config_.joint_states_topic.c_str(),
    monitor_config_.joint_commands_topic.c_str());
}

void RobotBackEndInterface::stopMonitorThread()
{
  monitor_stop_requested_.store(true);
  if (monitor_worker_.joinable()) {
    monitor_worker_.join();
  }
  monitor_running_.store(false);
}

void RobotBackEndInterface::rethrowMonitorException() const
{
  std::lock_guard<std::mutex> lock(monitor_exception_mutex_);
  if (monitor_exception_ != nullptr) {
    std::rethrow_exception(monitor_exception_);
  }
}

void RobotBackEndInterface::monitorLoop()
{
  auto next_wakeup = std::chrono::steady_clock::now();
  try {
    while (!monitor_stop_requested_.load()) {
      JointStates joint_states;
      BaseState base_state;
      if (getRobotStates(joint_states, base_state)) {
        JointCmd command;
        copyJointCmd(command);
        monitor_joint_states_publisher_->publish(jointStateMessage(joint_states));
        monitor_joint_commands_publisher_->publish(
          jointCommandMessage(command, joint_states.observation_timestamp));
      }

      next_wakeup += monitor_period_;
      const auto now = std::chrono::steady_clock::now();
      if (now > next_wakeup + monitor_period_) {
        next_wakeup = now;
      }
      std::this_thread::sleep_until(next_wakeup);
    }
  } catch (...) {
    {
      std::lock_guard<std::mutex> lock(monitor_exception_mutex_);
      monitor_exception_ = std::current_exception();
    }
    std::cerr << "Robot backend monitor thread stopped after an exception" << std::endl;
  }
  monitor_running_.store(false);
}

bool RobotBackEndInterface::getRobotStates(
  JointStates & joint_states,
  BaseState & base_state) const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!state_initialized_) {
    return false;
  }
  joint_states = joint_states_;
  base_state = base_state_;
  return true;
}

JointStates RobotBackEndInterface::getJointStates() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!state_initialized_) {
    throw std::runtime_error("Robot backend state is not initialized");
  }
  return joint_states_;
}

BaseState RobotBackEndInterface::getBaseState() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!state_initialized_) {
    throw std::runtime_error("Robot backend state is not initialized");
  }
  return base_state_;
}

void RobotBackEndInterface::setJointCmd(const JointCmd & command)
{
  validateJointCmd(command);
  std::lock_guard<std::mutex> lock(command_mutex_);
  joint_command_ = command;
}

void RobotBackEndInterface::setJointTorques(
  const std::vector<std::string> & joint_names,
  const std::vector<double> & joint_torques)
{
  if (joint_names.empty() || joint_names.size() != joint_torques.size()) {
    throw std::invalid_argument("Named joint torque arrays must be non-empty and equally sized");
  }
  if (!allFinite(joint_torques)) {
    throw std::invalid_argument("Named joint torques contain a non-finite value");
  }

  std::vector<std::size_t> indices;
  indices.reserve(joint_names.size());
  std::unordered_set<std::string> unique_names;
  unique_names.reserve(joint_names.size());
  for (const auto & joint_name : joint_names) {
    const auto joint = joint_index_by_name_.find(joint_name);
    if (joint == joint_index_by_name_.end()) {
      throw std::invalid_argument("Named torque references an unknown joint: " + joint_name);
    }
    if (!unique_names.insert(joint_name).second) {
      throw std::invalid_argument("Named torque contains a duplicate joint: " + joint_name);
    }
    indices.push_back(joint->second);
  }

  std::lock_guard<std::mutex> lock(command_mutex_);
  if (!buffers_initialized_) {
    throw std::runtime_error("Robot backend command buffer is not initialized");
  }
  for (std::size_t index = 0; index < indices.size(); ++index) {
    joint_command_.joint_torque[indices[index]] = joint_torques[index];
  }
}

JointCmd RobotBackEndInterface::getDefaultJointCmd() const
{
  std::lock_guard<std::mutex> lock(command_mutex_);
  if (!buffers_initialized_) {
    throw std::runtime_error("Robot backend command buffer is not initialized");
  }
  return default_joint_command_;
}

std::vector<std::string> RobotBackEndInterface::getJointNames() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!buffers_initialized_) {
    throw std::runtime_error("Robot backend state buffer is not initialized");
  }
  return joint_names_;
}

void RobotBackEndInterface::initializeStateBuffers(
  JointStates joint_states,
  BaseState base_state,
  JointCmd default_command)
{
  if (buffers_initialized_) {
    throw std::logic_error("Robot backend buffers have already been initialized");
  }

  joint_names_ = joint_states.joint_names;
  joint_index_by_name_.clear();
  joint_index_by_name_.reserve(joint_names_.size());
  for (std::size_t index = 0; index < joint_names_.size(); ++index) {
    joint_index_by_name_.emplace(joint_names_[index], index);
  }
  validateJointStates(joint_states);
  validateBaseState(base_state);
  validateJointCmd(default_command);
  if (joint_states.observation_timestamp != base_state.observation_timestamp) {
    throw std::invalid_argument("JointStates and BaseState timestamps must match");
  }

  {
    std::lock_guard<std::mutex> state_lock(state_mutex_);
    joint_states_ = std::move(joint_states);
    base_state_ = std::move(base_state);
    state_initialized_ = true;
  }
  {
    std::lock_guard<std::mutex> command_lock(command_mutex_);
    default_joint_command_ = default_command;
    joint_command_ = std::move(default_command);
  }
  buffers_initialized_ = true;
}

void RobotBackEndInterface::publishRobotStates(
  const JointStates & joint_states,
  const BaseState & base_state)
{
  validateJointStates(joint_states);
  validateBaseState(base_state);
  if (joint_states.observation_timestamp != base_state.observation_timestamp) {
    throw std::invalid_argument("JointStates and BaseState timestamps must match");
  }

  std::lock_guard<std::mutex> lock(state_mutex_);
  joint_states_ = joint_states;
  base_state_ = base_state;
  state_initialized_ = true;
}

void RobotBackEndInterface::copyJointCmd(JointCmd & command) const
{
  std::lock_guard<std::mutex> lock(command_mutex_);
  if (!buffers_initialized_) {
    throw std::runtime_error("Robot backend command buffer is not initialized");
  }
  command = joint_command_;
}

void RobotBackEndInterface::validateJointStates(const JointStates & joint_states) const
{
  const auto size = joint_states.joint_names.size();
  if (size == 0U) {
    throw std::invalid_argument("JointStates must contain at least one joint");
  }
  if (joint_states.joint_position.size() != size ||
    joint_states.joint_velocity.size() != size ||
    joint_states.joint_torque_estimate.size() != size)
  {
    throw std::invalid_argument("JointStates arrays must have matching sizes");
  }
  if (!std::isfinite(joint_states.observation_timestamp) ||
    !allFinite(joint_states.joint_position) ||
    !allFinite(joint_states.joint_velocity) ||
    !allFinite(joint_states.joint_torque_estimate))
  {
    throw std::invalid_argument("JointStates contains a non-finite value");
  }
  if (!joint_names_.empty() && joint_states.joint_names != joint_names_) {
    throw std::invalid_argument("JointStates joint ordering does not match the backend schema");
  }

  std::unordered_set<std::string> unique_names;
  unique_names.reserve(size);
  for (const auto & name : joint_states.joint_names) {
    if (name.empty() || !unique_names.insert(name).second) {
      throw std::invalid_argument("JointStates contains an empty or duplicate joint name");
    }
  }
}

void RobotBackEndInterface::validateBaseState(const BaseState & base_state) const
{
  if (!std::isfinite(base_state.observation_timestamp) ||
    !allFinite(base_state.position) ||
    !allFinite(base_state.orientation) ||
    !allFinite(base_state.linear_velocity) ||
    !allFinite(base_state.angular_velocity))
  {
    throw std::invalid_argument("BaseState contains a non-finite value");
  }
}

void RobotBackEndInterface::validateJointCmd(const JointCmd & command) const
{
  if (!buffers_initialized_ && joint_names_.empty()) {
    throw std::logic_error("Robot backend schema must be initialized before validating commands");
  }
  const auto size = joint_names_.size();
  if (command.joint_names != joint_names_ ||
    command.joint_position.size() != size ||
    command.joint_velocity.size() != size ||
    command.joint_torque.size() != size)
  {
    throw std::invalid_argument("JointCmd does not match the backend joint schema");
  }
  if (!allFinite(command.joint_position) ||
    !allFinite(command.joint_velocity) ||
    !allFinite(command.joint_torque))
  {
    throw std::invalid_argument("JointCmd contains a non-finite value");
  }
}

}  // namespace ulh_low_level_controller
