#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <ocs2_mpc/MPC_MRT_Interface.h>
#include <ocs2_robotic_tools/common/RotationDerivativesTransforms.h>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>
#include <yaml-cpp/yaml.h>

#include <ocs2_ros2_interfaces/mpc/MPC_ROS_Interface.h>
#include <ocs2_sqp/SqpMpc.h>

#include <humanoid_common_mpc/gait/MotionPhaseDefinition.h>
#include <humanoid_common_mpc/pinocchio_model/DynamicsHelperFunctions.h>
#include <full_ik_solver/config/full_ik_config_loader.hpp>
#include <full_ik_solver/input/pico_button_receiver.hpp>
#include <humanoid_common_mpc/common/Types.h>
#include <humanoid_common_mpc/gait/GaitSchedule.h>
#include <humanoid_common_mpc/swing_foot_planner/SwingTrajectoryPlanner.h>
#include <humanoid_common_mpc_ros2/visualization/HumanoidVisualizer.h>
#include <humanoid_wb_mpc/WBMpcSlidingContactInterface.h>
#include <humanoid_wb_mpc/dynamics/WBSlidingWheelDynamicsAD.h>
#include <humanoid_wb_mpc/dynamics/DynamicsHelperFunctions.h>
#include <ik_wb_mpc/BufferedIkWbMpcReferenceManager.h>
#include <ik_wb_mpc/FullIkBufferedReference.h>

#include "2wd_2ws_controller/2WD2WSController.h"
#include "interface/robotBackEndInterface.h"
#include "mujoco_simulator/mujoco_simulator.h"
#include "visualizer/visualizer_thread.h"

using namespace ocs2;
using namespace ocs2::humanoid;
using namespace ocs2::humanoid::ik_wb_mpc;

namespace {

Eigen::Affine3d transformMsgToEigen(const geometry_msgs::msg::TransformStamped& msg) {
  Eigen::Affine3d output = Eigen::Affine3d::Identity();
  output.translation() = Eigen::Vector3d(msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z);

  Eigen::Quaterniond rotation(msg.transform.rotation.w, msg.transform.rotation.x, msg.transform.rotation.y, msg.transform.rotation.z);
  if (rotation.norm() < 1.0e-9) {
    rotation = Eigen::Quaterniond::Identity();
  }
  output.linear() = rotation.normalized().toRotationMatrix();
  return output;
}

template <typename T>
T declareAndGet(rclcpp::Node& node, const std::string& name, const T& defaultValue) {
  node.declare_parameter<T>(name, defaultValue);
  return node.get_parameter(name).get_value<T>();
}

int declaredAxis(rclcpp::Node& node, const std::string& name, int defaultValue) {
  const int64_t value = declareAndGet<int64_t>(node, name, defaultValue);
  return static_cast<int>(value);
}

double axisValue(const sensor_msgs::msg::Joy& joy, int axisIndex) {
  if (axisIndex < 0 || static_cast<size_t>(axisIndex) >= joy.axes.size()) {
    return 0.0;
  }
  return static_cast<double>(joy.axes[static_cast<size_t>(axisIndex)]);
}

double deadbandAxis(double value, double deadband) {
  if (std::abs(value) <= deadband) {
    return 0.0;
  }
  return value;
}

enum class ReferenceTimeSource {
  RosClock,
  MujocoObservation,
};

enum class MpcInputMode {
  SlidingWheel,
  FreeWrench,
};

MpcInputMode parseMpcInputMode(const std::string& value) {
  if (value == "sliding_wheel") {
    return MpcInputMode::SlidingWheel;
  }
  if (value == "free_wrench") {
    return MpcInputMode::FreeWrench;
  }
  throw std::runtime_error("Unsupported mpc_input_mode '" + value + "'. Expected 'sliding_wheel' or 'free_wrench'.");
}

const char* toString(MpcInputMode mode) {
  switch (mode) {
    case MpcInputMode::SlidingWheel:
      return "sliding_wheel";
    case MpcInputMode::FreeWrench:
      return "free_wrench";
  }
  return "unknown";
}

std::unique_ptr<WBMpcSlidingContactInterface> makeSlidingContactInterface(const std::string& taskFile,
                                                                          const std::string& urdfFile,
                                                                          const std::string& referenceFile,
                                                                          MpcInputMode inputMode) {
  switch (inputMode) {
    case MpcInputMode::SlidingWheel:
      return std::make_unique<WBMpcSlidingWheelInterface>(taskFile, urdfFile, referenceFile, false);
    case MpcInputMode::FreeWrench:
      return std::make_unique<WBMpcSlidingContactInterface>(taskFile, urdfFile, referenceFile, false);
  }
  throw std::logic_error("Unhandled MPC input mode");
}

ReferenceTimeSource parseReferenceTimeSource(std::string value, std::string defaultValue) {
  if (value == "auto") {
    value = std::move(defaultValue);
  }

  if (value == "ros_clock" || value == "ros") {
    return ReferenceTimeSource::RosClock;
  }
  if (value == "mujoco_observation" || value == "mujoco" || value == "observation") {
    return ReferenceTimeSource::MujocoObservation;
  }
  throw std::runtime_error("ik_reference.time_source must be 'auto', 'ros_clock', or 'mujoco_observation'");
}

const char* referenceTimeSourceName(ReferenceTimeSource source) {
  switch (source) {
    case ReferenceTimeSource::RosClock:
      return "ros_clock";
    case ReferenceTimeSource::MujocoObservation:
      return "mujoco_observation";
  }
  return "unknown";
}

std::unordered_map<std::string, double> mpcInitialJointMap(const vector_t& initialState, const std::vector<std::string>& mpcJointNames) {
  std::unordered_map<std::string, double> values;
  values.reserve(mpcJointNames.size());

  const Eigen::Index jointStart = 6;
  for (size_t i = 0; i < mpcJointNames.size(); ++i) {
    const Eigen::Index stateIndex = jointStart + static_cast<Eigen::Index>(i);
    if (stateIndex < initialState.size()) {
      values[mpcJointNames[i]] = initialState[stateIndex];
    }
  }
  return values;
}

void syncNamedJointValues(const std::vector<std::string>& names,
                          const std::unordered_map<std::string, double>& values,
                          std::vector<double>& output) {
  if (output.size() != names.size()) {
    output.assign(names.size(), 0.0);
  }

  for (size_t i = 0; i < names.size(); ++i) {
    const std::unordered_map<std::string, double>::const_iterator valueIt = values.find(names[i]);
    if (valueIt != values.end()) {
      output[i] = valueIt->second;
    }
  }
}

void alignFullIkConfigWithMpcInitialState(full_ik_solver::FullIkConfig& fullIkConfig,
                                         const vector_t& initialState,
                                         const std::vector<std::string>& mpcJointNames) {
  if (initialState.size() > 2) {
    fullIkConfig.initial_base_height = initialState(2);
  }

  const std::unordered_map<std::string, double> initialJointValues = mpcInitialJointMap(initialState, mpcJointNames);
  for (const full_ik_solver::Side side : full_ik_solver::allSides()) {
    syncNamedJointValues(fullIkConfig.legParams(side).joint_names, initialJointValues, fullIkConfig.initialLegPositions(side));
  }
}

geometry_msgs::msg::Pose eigenToPoseMsg(const Eigen::Affine3d& transform) {
  geometry_msgs::msg::Pose pose;
  pose.position.x = transform.translation().x();
  pose.position.y = transform.translation().y();
  pose.position.z = transform.translation().z();

  Eigen::Quaterniond quaternion(transform.linear());
  quaternion.normalize();
  pose.orientation.w = quaternion.w();
  pose.orientation.x = quaternion.x();
  pose.orientation.y = quaternion.y();
  pose.orientation.z = quaternion.z();
  return pose;
}

struct PicoTargetSnapshot {
  full_ik_solver::OptionalPoseSet hand;
  full_ik_solver::OptionalPoseSet elbow;
  full_ik_solver::OptionalPoseSet handForIk;
  full_ik_solver::OptionalPoseSet elbowForIk;
};

std::string packageShareFile(const std::string& packageName, const std::vector<std::string>& relativeParts) {
  std::filesystem::path path(ament_index_cpp::get_package_share_directory(packageName));
  for (const std::string& part : relativeParts) {
    path /= part;
  }
  return path.string();
}

std::chrono::nanoseconds periodFromRate(double rateHz, const std::string& label) {
  if (!std::isfinite(rateHz) || rateHz <= 0.0) {
    throw std::runtime_error(label + " must be positive and finite");
  }
  const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / rateHz));
  if (period.count() <= 0) {
    throw std::runtime_error(label + " period is below clock resolution");
  }
  return period;
}

double readRequiredDouble(const YAML::Node& node, const std::string& key) {
  if (!node[key]) {
    throw std::runtime_error("Missing required config key: " + key);
  }
  return node[key].as<double>();
}

double readOptionalDouble(const YAML::Node& node, const std::string& key, double fallback) {
  return node && node[key] ? node[key].as<double>() : fallback;
}

bool readOptionalBool(const YAML::Node& node, const std::string& key, bool fallback) {
  return node && node[key] ? node[key].as<bool>() : fallback;
}

std::string readRequiredString(const YAML::Node& node, const std::string& key) {
  if (!node[key]) {
    throw std::runtime_error("Missing required config key: " + key);
  }
  return node[key].as<std::string>();
}

struct JointCommandGain {
  double kp = 0.0;
  double kd = 0.0;
  double defaultPosition = 0.0;
  double effortLimit = std::numeric_limits<double>::infinity();
};

struct TorqueMarginMonitorConfig {
  bool enabled = true;
  double publishRateHz = 500.0;
  std::size_t qosDepth = 10;
  double warningRatio = 0.80;
  double criticalRatio = 0.95;
  std::string totalTopic = "/g1/ulh_mpc/torque_command_total";
  std::string pdTopic = "/g1/ulh_mpc/torque_command_pd";
  std::string feedforwardTopic = "/g1/ulh_mpc/torque_command_ff";
  std::string marginTopic = "/g1/ulh_mpc/torque_margin";
};

struct IntegratedPdConfig {
  std::unordered_map<std::string, JointCommandGain> gainsByJoint;
  TorqueMarginMonitorConfig monitor;
};

struct PlanarVelocityCommandFilterConfig {
  bool enabled = true;
  double cutoffHz = 1.3;
  double maxLinearAcceleration = 2.0;
  double maxYawAcceleration = 4.0;
};

struct WheelCommandZeroGateConfig {
  bool enabled = true;
  double commandNormThreshold = 0.02;
};

struct ContactVelocityServoConfig {
  bool enabled = true;
  double xyKp = 1.0;
  double yawKp = 1.0;
  double maxXySpeed = 0.20;
  double maxYawRate = 0.60;
  double deadbandXy = 0.003;
  double deadbandYaw = 0.01;
};

struct PlanarVelocityCommandFilterState {
  ulh_robot_backend::PlanarVelocity velocity;
  bool initialized = false;
};

void appendPdGroup(const YAML::Node& controllerNode, const std::string& groupKey, IntegratedPdConfig& config) {
  const YAML::Node group = controllerNode[groupKey];
  if (!group) {
    return;
  }
  if (!group.IsSequence()) {
    throw std::runtime_error("PD config group must be a sequence: " + groupKey);
  }

  for (const YAML::Node& entry : group) {
    const std::string jointName = readRequiredString(entry, "joint_name");
    JointCommandGain gain;
    gain.kp = readRequiredDouble(entry, "kp");
    gain.kd = readRequiredDouble(entry, "kd");
    gain.defaultPosition = readRequiredDouble(entry, "default");
    gain.effortLimit = readOptionalDouble(entry, "effort_limit", gain.effortLimit);
    if (!std::isfinite(gain.kp) || !std::isfinite(gain.kd) || !std::isfinite(gain.defaultPosition) ||
        gain.kp < 0.0 || gain.kd < 0.0 || std::isnan(gain.effortLimit) || gain.effortLimit <= 0.0) {
      throw std::runtime_error("Invalid PD gain for joint: " + jointName);
    }
    if (!config.gainsByJoint.emplace(jointName, gain).second) {
      throw std::runtime_error("Duplicate joint in PD config: " + jointName);
    }
  }
}

IntegratedPdConfig loadIntegratedPdConfig(const std::string& configPath) {
  const YAML::Node root = YAML::LoadFile(configPath);
  const YAML::Node controllerNode = root["low_level_controller"];
  if (!controllerNode) {
    throw std::runtime_error("PD config must contain low_level_controller root");
  }

  IntegratedPdConfig config;
  appendPdGroup(controllerNode, "upper_joints", config);
  appendPdGroup(controllerNode, "lower_steering_joints", config);
  appendPdGroup(controllerNode, "lower_drive_joints", config);

  const YAML::Node monitorNode = root["torque_monitor"];
  config.monitor.enabled = readOptionalBool(monitorNode, "enabled", config.monitor.enabled);
  config.monitor.publishRateHz = readOptionalDouble(monitorNode, "publish_rate_hz", config.monitor.publishRateHz);
  config.monitor.qosDepth = static_cast<std::size_t>(readOptionalDouble(monitorNode, "qos_depth", static_cast<double>(config.monitor.qosDepth)));
  config.monitor.warningRatio = readOptionalDouble(monitorNode, "warning_ratio", config.monitor.warningRatio);
  config.monitor.criticalRatio = readOptionalDouble(monitorNode, "critical_ratio", config.monitor.criticalRatio);
  if (monitorNode["total_topic"]) {
    config.monitor.totalTopic = monitorNode["total_topic"].as<std::string>();
  }
  if (monitorNode["pd_topic"]) {
    config.monitor.pdTopic = monitorNode["pd_topic"].as<std::string>();
  }
  if (monitorNode["feedforward_topic"]) {
    config.monitor.feedforwardTopic = monitorNode["feedforward_topic"].as<std::string>();
  }
  if (monitorNode["margin_topic"]) {
    config.monitor.marginTopic = monitorNode["margin_topic"].as<std::string>();
  }
  if (config.monitor.enabled &&
      (!std::isfinite(config.monitor.publishRateHz) || config.monitor.publishRateHz <= 0.0 || config.monitor.qosDepth == 0U ||
       !std::isfinite(config.monitor.warningRatio) || !std::isfinite(config.monitor.criticalRatio) ||
       config.monitor.warningRatio < 0.0 || config.monitor.criticalRatio <= config.monitor.warningRatio ||
       config.monitor.totalTopic.empty() || config.monitor.pdTopic.empty() || config.monitor.feedforwardTopic.empty() ||
       config.monitor.marginTopic.empty())) {
    throw std::runtime_error("torque_monitor config contains an invalid value");
  }
  return config;
}

struct LoadedUlhQpConfig {
  ulh_robot_backend::TwoWDTwoWSControllerConfig controllerConfig;
  double commandTimeout = 0.5;
  double gravity = 9.81;
  double wheelFootMass = 0.0;
};

void loadUlhModelInfo(const std::string& modelInfoPath, LoadedUlhQpConfig& loadedConfig) {
  const YAML::Node root = YAML::LoadFile(modelInfoPath);
  const YAML::Node params = root["/**"] ? root["/**"]["ros__parameters"] : YAML::Node();
  if (!params) {
    throw std::runtime_error("Model info config must contain /**/ros__parameters root");
  }

  auto& qp = loadedConfig.controllerConfig.qp;
  loadedConfig.gravity = readRequiredDouble(params, "gravity");
  loadedConfig.commandTimeout = readRequiredDouble(params, "command_timeout");
  loadedConfig.wheelFootMass = readRequiredDouble(params, "wheel_foot_mass");
  qp.wheel_radius = readOptionalDouble(params, "wheel_radius", qp.wheel_radius);
  qp.front_wheel_x = readOptionalDouble(params, "front_wheel_x", qp.front_wheel_x);
  qp.rear_wheel_x = readOptionalDouble(params, "rear_wheel_x", qp.rear_wheel_x);
  qp.max_drive_velocity = readOptionalDouble(params, "max_drive_velocity", qp.max_drive_velocity);
  qp.max_drive_torque = readOptionalDouble(params, "max_drive_torque", qp.max_drive_torque);
  qp.max_steering_velocity = readOptionalDouble(params, "max_steering_velocity", qp.max_steering_velocity);
  qp.max_steering_torque = readOptionalDouble(params, "max_steering_torque", qp.max_steering_torque);
  qp.steering_inertia_z = readOptionalDouble(params, "steering_inertia_z", qp.steering_inertia_z);
  qp.drive_inertia_z = readOptionalDouble(params, "drive_inertia_z", qp.drive_inertia_z);
  qp.drive_inertia_y = readOptionalDouble(params, "drive_inertia_y", qp.drive_inertia_y);
  qp.contact_patch_radius = readOptionalDouble(params, "contact_patch_radius", qp.contact_patch_radius);
  qp.friction_mu = readOptionalDouble(params, "friction_mu", qp.friction_mu);
}

LoadedUlhQpConfig loadUlhQpConfig(const std::string& controllerPath, const std::string& modelInfoPath) {
  LoadedUlhQpConfig loadedConfig;
  loadUlhModelInfo(modelInfoPath, loadedConfig);

  const YAML::Node root = YAML::LoadFile(controllerPath);
  const YAML::Node controllerNode =
      root["2WD2WSQPController"] ? root["2WD2WSQPController"] : root["velocity_controller"]["ros__parameters"];
  if (!controllerNode) {
    throw std::runtime_error("QP config must contain 2WD2WSQPController or velocity_controller/ros__parameters root");
  }

  auto& qp = loadedConfig.controllerConfig.qp;
  qp.minimum_steering_speed = readOptionalDouble(controllerNode, "minimum_steering_speed", qp.minimum_steering_speed);
  qp.max_drive_acceleration = readOptionalDouble(controllerNode, "max_drive_acceleration", qp.max_drive_acceleration);
  qp.qp_dt = readOptionalDouble(controllerNode, "qp_dt", qp.qp_dt);
  qp.friction_velocity_deadband = readOptionalDouble(controllerNode, "friction_velocity_deadband", qp.friction_velocity_deadband);
  qp.qp_steering_angle_weight = readOptionalDouble(controllerNode, "qp_steering_angle_weight", qp.qp_steering_angle_weight);
  qp.qp_drive_velocity_weight = readOptionalDouble(controllerNode, "qp_drive_velocity_weight", qp.qp_drive_velocity_weight);
  qp.qp_steering_torque_weight = readOptionalDouble(controllerNode, "qp_steering_torque_weight", qp.qp_steering_torque_weight);
  qp.qp_drive_torque_weight = readOptionalDouble(controllerNode, "qp_drive_torque_weight", qp.qp_drive_torque_weight);
  qp.steering_reverse_hysteresis_rad =
      readOptionalDouble(controllerNode, "steering_reverse_hysteresis_rad", qp.steering_reverse_hysteresis_rad);
  const YAML::Node projectionNode = controllerNode["planar_velocity_projection"];
  if (projectionNode) {
    qp.enable_planar_velocity_projection =
        readOptionalBool(projectionNode, "enabled", qp.enable_planar_velocity_projection);
    qp.planar_vx_weight = readOptionalDouble(projectionNode, "vx_weight", qp.planar_vx_weight);
    qp.planar_vy_weight = readOptionalDouble(projectionNode, "vy_weight", qp.planar_vy_weight);
    qp.planar_wz_weight = readOptionalDouble(projectionNode, "wz_weight", qp.planar_wz_weight);
    qp.planar_projection_tolerance =
        readOptionalDouble(projectionNode, "tolerance", qp.planar_projection_tolerance);
  }
  qp.enable_planar_velocity_projection =
      readOptionalBool(controllerNode, "planar_velocity_projection_enabled", qp.enable_planar_velocity_projection);
  qp.planar_vx_weight =
      readOptionalDouble(controllerNode, "planar_velocity_projection_vx_weight", qp.planar_vx_weight);
  qp.planar_vy_weight =
      readOptionalDouble(controllerNode, "planar_velocity_projection_vy_weight", qp.planar_vy_weight);
  qp.planar_wz_weight =
      readOptionalDouble(controllerNode, "planar_velocity_projection_wz_weight", qp.planar_wz_weight);
  qp.planar_projection_tolerance =
      readOptionalDouble(controllerNode, "planar_velocity_projection_tolerance", qp.planar_projection_tolerance);

  auto& pd = loadedConfig.controllerConfig.pd;
  pd.steering = ulh_robot_backend::PDJointConfig{
      "lower_steering", readOptionalDouble(controllerNode, "steering_feedback_kp", 0.0),
      readOptionalDouble(controllerNode, "steering_feedback_kd", 0.0), 0.0, qp.max_steering_torque};
  pd.drive = ulh_robot_backend::PDJointConfig{
      "lower_drive", readOptionalDouble(controllerNode, "drive_feedback_kp", 0.0), 0.0, 0.0, qp.max_drive_torque};

  return loadedConfig;
}

PlanarVelocityCommandFilterConfig loadWheelCommandFilterConfig(
    const std::string& controllerPath,
    const PlanarVelocityCommandFilterConfig& fallback) {
  const YAML::Node root = YAML::LoadFile(controllerPath);
  const YAML::Node controllerNode =
      root["2WD2WSQPController"] ? root["2WD2WSQPController"] : root["velocity_controller"]["ros__parameters"];
  if (!controllerNode) {
    return fallback;
  }

  PlanarVelocityCommandFilterConfig config = fallback;
  const YAML::Node filterNode = controllerNode["wheel_cmd_filter"];
  if (filterNode) {
    config.enabled = readOptionalBool(filterNode, "enabled", config.enabled);
    config.cutoffHz = readOptionalDouble(filterNode, "cutoff_hz", config.cutoffHz);
    config.maxLinearAcceleration = readOptionalDouble(filterNode, "max_linear_accel", config.maxLinearAcceleration);
    config.maxYawAcceleration = readOptionalDouble(filterNode, "max_yaw_accel", config.maxYawAcceleration);
  }
  config.enabled = readOptionalBool(controllerNode, "wheel_cmd_filter_enabled", config.enabled);
  config.cutoffHz = readOptionalDouble(controllerNode, "wheel_cmd_filter_cutoff_hz", config.cutoffHz);
  config.maxLinearAcceleration = readOptionalDouble(controllerNode, "wheel_cmd_filter_max_linear_accel", config.maxLinearAcceleration);
  config.maxYawAcceleration = readOptionalDouble(controllerNode, "wheel_cmd_filter_max_yaw_accel", config.maxYawAcceleration);
  return config;
}

WheelCommandZeroGateConfig loadWheelCommandZeroGateConfig(const std::string& controllerPath, const WheelCommandZeroGateConfig& fallback) {
  const YAML::Node root = YAML::LoadFile(controllerPath);
  const YAML::Node controllerNode =
      root["2WD2WSQPController"] ? root["2WD2WSQPController"] : root["velocity_controller"]["ros__parameters"];
  if (!controllerNode) {
    return fallback;
  }

  WheelCommandZeroGateConfig config = fallback;
  const YAML::Node gateNode = controllerNode["wheel_cmd_zero_gate"];
  if (gateNode) {
    config.enabled = readOptionalBool(gateNode, "enabled", config.enabled);
    config.commandNormThreshold = readOptionalDouble(gateNode, "command_norm_threshold", config.commandNormThreshold);
  }
  config.enabled = readOptionalBool(controllerNode, "wheel_cmd_zero_gate_enabled", config.enabled);
  config.commandNormThreshold =
      readOptionalDouble(controllerNode, "wheel_cmd_zero_gate_command_norm_threshold", config.commandNormThreshold);
  return config;
}

ContactVelocityServoConfig loadContactVelocityServoConfig(const std::string& controllerPath, const ContactVelocityServoConfig& fallback) {
  const YAML::Node root = YAML::LoadFile(controllerPath);
  const YAML::Node controllerNode =
      root["2WD2WSQPController"] ? root["2WD2WSQPController"] : root["velocity_controller"]["ros__parameters"];
  if (!controllerNode) {
    return fallback;
  }

  ContactVelocityServoConfig config = fallback;
  const YAML::Node servoNode = controllerNode["contact_velocity_servo"];
  if (servoNode) {
    config.enabled = readOptionalBool(servoNode, "enabled", config.enabled);
    config.xyKp = readOptionalDouble(servoNode, "xy_kp", config.xyKp);
    config.yawKp = readOptionalDouble(servoNode, "yaw_kp", config.yawKp);
    config.maxXySpeed = readOptionalDouble(servoNode, "max_xy_speed", config.maxXySpeed);
    config.maxYawRate = readOptionalDouble(servoNode, "max_yaw_rate", config.maxYawRate);
    config.deadbandXy = readOptionalDouble(servoNode, "deadband_xy", config.deadbandXy);
    config.deadbandYaw = readOptionalDouble(servoNode, "deadband_yaw", config.deadbandYaw);
  }
  config.enabled = readOptionalBool(controllerNode, "contact_velocity_servo_enabled", config.enabled);
  config.xyKp = readOptionalDouble(controllerNode, "contact_velocity_servo_xy_kp", config.xyKp);
  config.yawKp = readOptionalDouble(controllerNode, "contact_velocity_servo_yaw_kp", config.yawKp);
  config.maxXySpeed = readOptionalDouble(controllerNode, "contact_velocity_servo_max_xy_speed", config.maxXySpeed);
  config.maxYawRate = readOptionalDouble(controllerNode, "contact_velocity_servo_max_yaw_rate", config.maxYawRate);
  config.deadbandXy = readOptionalDouble(controllerNode, "contact_velocity_servo_deadband_xy", config.deadbandXy);
  config.deadbandYaw = readOptionalDouble(controllerNode, "contact_velocity_servo_deadband_yaw", config.deadbandYaw);
  return config;
}

}  // namespace

// PicoTargetVisualizer publishes the exact TF targets consumed by IK.
//
// Input:
// - Target poses resolved in the configured full-IK world frame.
//
// Output:
// - RViz MarkerArray with hand spheres, elbow spheres, and hand orientation arrows.
//
// Main API:
// - publish(): draw present targets and delete stale markers when a TF is absent.
class PicoTargetVisualizer final {
 public:
  PicoTargetVisualizer(rclcpp::Node& node, const std::string& worldFrame)
      : node_(node),
        worldFrame_(worldFrame) {
    markerPublisher_ = node_.create_publisher<visualization_msgs::msg::MarkerArray>("full_ik/pico_target_markers", 10);
  }

  void publish(const PicoTargetSnapshot& targets, const rclcpp::Time& stamp) const {
    visualization_msgs::msg::MarkerArray markers;

    for (const full_ik_solver::Side side : full_ik_solver::allSides()) {
      appendPoseMarkers(markers, targets.hand[full_ik_solver::sideIndex(side)], side, true, stamp);
      appendPoseMarkers(markers, targets.elbow[full_ik_solver::sideIndex(side)], side, false, stamp);
    }

    markerPublisher_->publish(markers);
  }

 private:
  enum class TargetKind : int {
    Hand = 0,
    Elbow = 10,
    HandArrow = 20,
  };

  void appendPoseMarkers(visualization_msgs::msg::MarkerArray& markers,
                         const std::optional<Eigen::Affine3d>& target,
                         full_ik_solver::Side side,
                         bool includeArrow,
                         const rclcpp::Time& stamp) const {
    const int sideOffset = static_cast<int>(full_ik_solver::sideIndex(side));
    const int sphereBase = includeArrow ? static_cast<int>(TargetKind::Hand) : static_cast<int>(TargetKind::Elbow);

    visualization_msgs::msg::Marker sphere = makeBaseMarker(sphereBase + sideOffset, includeArrow ? "pico_hand_target" : "pico_elbow_target", stamp);
    sphere.type = visualization_msgs::msg::Marker::SPHERE;
    sphere.scale.x = includeArrow ? 0.055 : 0.04;
    sphere.scale.y = includeArrow ? 0.055 : 0.04;
    sphere.scale.z = includeArrow ? 0.055 : 0.04;
    setSideColor(sphere, side, includeArrow);

    if (target.has_value()) {
      sphere.action = visualization_msgs::msg::Marker::ADD;
      sphere.pose = eigenToPoseMsg(target.value());
    } else {
      sphere.action = visualization_msgs::msg::Marker::DELETE;
    }
    markers.markers.push_back(sphere);

    if (!includeArrow) {
      return;
    }

    visualization_msgs::msg::Marker arrow = makeBaseMarker(static_cast<int>(TargetKind::HandArrow) + sideOffset, "pico_hand_axis", stamp);
    arrow.type = visualization_msgs::msg::Marker::ARROW;
    arrow.scale.x = 0.12;
    arrow.scale.y = 0.018;
    arrow.scale.z = 0.018;
    setSideColor(arrow, side, true);

    if (target.has_value()) {
      arrow.action = visualization_msgs::msg::Marker::ADD;
      arrow.pose = eigenToPoseMsg(target.value());
    } else {
      arrow.action = visualization_msgs::msg::Marker::DELETE;
    }
    markers.markers.push_back(arrow);
  }

  visualization_msgs::msg::Marker makeBaseMarker(int id, const std::string& ns, const rclcpp::Time& stamp) const {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = worldFrame_;
    marker.header.stamp = stamp;
    marker.ns = ns;
    marker.id = id;
    marker.lifetime = rclcpp::Duration::from_seconds(0.25);
    marker.pose.orientation.w = 1.0;
    return marker;
  }

  static void setSideColor(visualization_msgs::msg::Marker& marker, full_ik_solver::Side side, bool strong) {
    marker.color.a = strong ? 0.9F : 0.65F;
    if (side == full_ik_solver::Side::Left) {
      marker.color.r = 0.1F;
      marker.color.g = 0.75F;
      marker.color.b = strong ? 0.95F : 0.55F;
    } else {
      marker.color.r = 0.95F;
      marker.color.g = 0.55F;
      marker.color.b = 0.1F;
    }
  }

  rclcpp::Node& node_;
  std::string worldFrame_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markerPublisher_;
};

// PicoInputMonitor centralizes normal Pico transport and command diagnostics.
//
// Input:
// - Joy callback timestamps, latched posture commands, target TF snapshot, and
//   joystick-derived base velocity command.
//
// Output:
// - One event print for each consumed posture command and one throttled health
//   line for the whole Pico pipeline.
//
// Main API:
// - recordJoy() is called by the Joy callback.
// - printCommandEvent() reports semantic posture commands.
// - printHealth() reports transport freshness without echoing raw button state.
class PicoInputMonitor final {
 public:
  PicoInputMonitor(rclcpp::Node& node, std::string joyTopic, bool enabled)
      : node_(node),
        joyTopic_(std::move(joyTopic)),
        enabled_(enabled) {
  }

  void recordJoy(const rclcpp::Time& stamp, const sensor_msgs::msg::Joy& joy) {
    if (!enabled_) {
      return;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    lastJoyTime_ = stamp;
    axisCount_ = joy.axes.size();
    buttonCount_ = joy.buttons.size();
    for (size_t i = 0; i < rawAxes_.size(); ++i) {
      rawAxes_[i] = axisValue(joy, static_cast<int>(i));
    }
    receivedJoy_ = true;
    ++joyCount_;
  }

  void printCommandEvent(const full_ik_solver::PicoPostureButtons& buttons, const vector4_t& baseCommand) const {
    if (!enabled_) {
      return;
    }
    if (!full_ik_solver::hasPostureCommand(buttons)) {
      return;
    }

    RCLCPP_INFO(node_.get_logger(), "pico posture cmd: %s; base_cmd vx=%.3f vy=%.3f wz=%.3f",
                full_ik_solver::postureCommandText(buttons).c_str(), baseCommand(0), baseCommand(1), baseCommand(3));
  }

  void printHealth(const PicoTargetSnapshot& targets, const vector4_t& baseCommand) const {
    if (!enabled_) {
      return;
    }

    const rclcpp::Time now = node_.now();

    bool receivedJoy = false;
    double joyAge = 0.0;
    size_t joyCount = 0;
    size_t axisCount = 0;
    size_t buttonCount = 0;
    std::array<double, 4> rawAxes{};
    {
      std::lock_guard<std::mutex> lock(mutex_);
      receivedJoy = receivedJoy_;
      joyAge = receivedJoy_ ? (now - lastJoyTime_).seconds() : -1.0;
      joyCount = joyCount_;
      axisCount = axisCount_;
      buttonCount = buttonCount_;
      rawAxes = rawAxes_;
    }

    if (!receivedJoy) {
      RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000, "pico pipeline: no Joy received on %s",
                           joyTopic_.c_str());
      return;
    }

    RCLCPP_INFO_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
                         "pico pipeline: joy_age=%.3fs count=%zu axes=%zu buttons=%zu raw_axes=(%.3f, %.3f, %.3f, %.3f) "
                         "hand_tf=%zu/2 elbow_tf=%zu/2 base_cmd=(%.3f, %.3f, %.3f)",
                         joyAge, joyCount, axisCount, buttonCount, rawAxes[0], rawAxes[1], rawAxes[2], rawAxes[3],
                         countTargets(targets.hand), countTargets(targets.elbow), baseCommand(0), baseCommand(1), baseCommand(3));
  }

 private:
  static size_t countTargets(const full_ik_solver::OptionalPoseSet& targets) {
    size_t count = 0;
    for (const std::optional<Eigen::Affine3d>& target : targets) {
      if (target.has_value()) {
        ++count;
      }
    }
    return count;
  }

  rclcpp::Node& node_;
  std::string joyTopic_;
  bool enabled_ = false;

  mutable std::mutex mutex_;
  rclcpp::Time lastJoyTime_;
  size_t joyCount_ = 0;
  size_t axisCount_ = 0;
  size_t buttonCount_ = 0;
  std::array<double, 4> rawAxes_{};
  bool receivedJoy_ = false;
};

// FullIkMpcRosInputBridge owns ROS transport for the buffered full-IK reference.
//
// Input:
// - Joy buttons/axes, joint states, and configured hand/elbow TF targets.
//
// Output:
// - FullIkPicoCommand snapshots pushed into FullIkBufferedReference at the
//   configured Pico input rate.
//
// Main public API:
// - Constructor wires subscriptions and timer.
//
// Target/core function:
// - snapshotAndPush() converts ROS input into one typed command while keeping
//   ROS callbacks free of solver and MPC logic.
class FullIkMpcRosInputBridge final {
 public:
  FullIkMpcRosInputBridge(rclcpp::Node& node,
                          const full_ik_solver::FullIkConfig& fullIkConfig,
                          const FullIkBufferedReferenceConfig& referenceConfig,
                          const vector_t& initialState,
                          const std::vector<std::string>& mpcJointNames,
                          std::shared_ptr<FullIkBufferedReference> fullIkReferencePtr,
                          std::string defaultReferenceTimeSource,
                          std::shared_ptr<std::atomic<double>> mpcObservationTime)
      : node_(node),
        fullIkConfig_(fullIkConfig),
        fullIkReferencePtr_(std::move(fullIkReferencePtr)),
        mpcObservationTime_(std::move(mpcObservationTime)),
        targetVisualizer_(node_, fullIkConfig_.world_frame),
        inputMonitor_(node_, fullIkConfig_.joy_topic, declareAndGet<bool>(node_, "pico_monitor.enabled", false)),
        tfBuffer_(node_.get_clock()),
        tfListener_(tfBuffer_) {
    if (fullIkReferencePtr_ == nullptr) {
      throw std::invalid_argument("FullIkMpcRosInputBridge requires a full IK reference");
    }
    if (mpcObservationTime_ == nullptr) {
      throw std::invalid_argument("FullIkMpcRosInputBridge requires a shared MPC observation time");
    }

    referenceTimeSource_ = parseReferenceTimeSource(declareAndGet<std::string>(node_, "ik_reference.time_source", "auto"),
                                                    std::move(defaultReferenceTimeSource));
    fallbackTargetsEnabled_ = declareAndGet<bool>(node_, "pico_target_fallback.enabled", true);
    declareVelocityParameters();
    initializeJointSeeds(initialState, mpcJointNames);

    joySub_ = node_.create_subscription<sensor_msgs::msg::Joy>(
        fullIkConfig_.joy_topic, 10, [this](const sensor_msgs::msg::Joy::SharedPtr msg) { handleJoy(msg); });
    jointStateSub_ = node_.create_subscription<sensor_msgs::msg::JointState>(
        fullIkConfig_.joint_state_topic, 10,
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) { handleJointState(msg); });

    timer_ = node_.create_wall_timer(std::chrono::duration<double>(1.0 / referenceConfig.picoInputHz),
                                     [this]() { snapshotAndPush(); });
    RCLCPP_INFO(node_.get_logger(), "Full IK reference buffer time source: %s", referenceTimeSourceName(referenceTimeSource_));
  }

 private:
  struct VelocityAxisConfig {
    int vx = 0;
    int vy = 1;
    int height = 2;
    int yaw = 3;
    vector4_t scale = vector4_t::Ones();
    double deadband = 0.08;
    double staleTimeout = 0.4;
  };

  // --------------------------------------------------------------------------
  // ROS Input Callbacks
  // --------------------------------------------------------------------------

  void handleJoy(const sensor_msgs::msg::Joy::SharedPtr msg) {
    buttonReceiver_.updateFromJoy(*msg);

    {
      std::lock_guard<std::mutex> lock(inputMutex_);
      latestJoy_ = *msg;
      lastJoyWallTime_ = std::chrono::steady_clock::now();
      receivedJoy_ = true;
    }

    inputMonitor_.recordJoy(node_.now(), *msg);
  }

  void handleJointState(const sensor_msgs::msg::JointState::SharedPtr msg) {
    std::unordered_map<std::string, double> values;
    for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
      values[msg->name[i]] = msg->position[i];
    }

    std::lock_guard<std::mutex> lock(inputMutex_);
    for (const full_ik_solver::Side side : full_ik_solver::allSides()) {
      updateSubset(fullIkConfig_.legParams(side).joint_names, values, latestJointSeed_.leg(side));
      updateSubset(fullIkConfig_.armParams(side).joint_names, values, latestJointSeed_.arm(side));
    }
    lastJointStateTime_ = node_.now();
    receivedJointState_ = true;
  }

  // --------------------------------------------------------------------------
  // Timer Snapshot
  // --------------------------------------------------------------------------

  void snapshotAndPush() {
    const std::optional<double> referenceTime = referenceTimeSeconds();
    if (!referenceTime.has_value()) {
      RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
                           "waiting for first MuJoCo observation time before pushing full IK reference");
      return;
    }

    const PicoTargetSnapshot targets = snapshotTargets();

    FullIkPicoCommand command;
    command.ikInput = snapshotIkInput(targets, referenceTime.value());
    command.baseVelocityCommand = snapshotBaseVelocityCommand();
    command.mpcTime = referenceTime.value();
    command.valid = true;

    fullIkReferencePtr_->pushPicoCommand(command);
    targetVisualizer_.publish(targets, node_.now());
    inputMonitor_.printCommandEvent(command.ikInput.buttons, command.baseVelocityCommand);
    inputMonitor_.printHealth(targets, command.baseVelocityCommand);
  }

  std::optional<double> referenceTimeSeconds() const {
    if (referenceTimeSource_ == ReferenceTimeSource::RosClock) {
      return node_.now().seconds();
    }

    const double observationTime = mpcObservationTime_->load(std::memory_order_acquire);
    if (!std::isfinite(observationTime)) {
      return std::nullopt;
    }
    return observationTime;
  }

  full_ik_solver::FullIkInput snapshotIkInput(const PicoTargetSnapshot& targets, double referenceTime) {
    full_ik_solver::FullIkInput input;
    {
      std::lock_guard<std::mutex> lock(inputMutex_);
      input.buttons = buttonReceiver_.consume();
      input.seed = latestJointSeed_;
    }

    for (const full_ik_solver::Side side : full_ik_solver::allSides()) {
      input.handTarget(side) = targets.handForIk[full_ik_solver::sideIndex(side)];
      input.elbowTarget(side) = targets.elbowForIk[full_ik_solver::sideIndex(side)];
    }
    input.targets_are_anchor_relative = fullIkConfig_.use_anchor_relative_targets && !fullIkConfig_.target_anchor_frame.empty();
    input.time = referenceTime;
    return input;
  }

  vector4_t snapshotBaseVelocityCommand() const {
    std::lock_guard<std::mutex> lock(inputMutex_);
    if (!receivedJoy_) {
      return vector4_t::Zero();
    }
    const std::chrono::duration<double> joyAgeDuration = std::chrono::steady_clock::now() - lastJoyWallTime_;
    const double joyAge = joyAgeDuration.count();
    if (!std::isfinite(joyAge) || joyAge < 0.0 || joyAge > velocityAxisConfig_.staleTimeout) {
      return vector4_t::Zero();
    }

    vector4_t command = vector4_t::Zero();
    command(0) = velocityAxisConfig_.scale(0) * deadbandAxis(axisValue(latestJoy_, velocityAxisConfig_.vx), velocityAxisConfig_.deadband);
    command(1) = -velocityAxisConfig_.scale(1) * deadbandAxis(axisValue(latestJoy_, velocityAxisConfig_.vy), velocityAxisConfig_.deadband);
    command(2) = velocityAxisConfig_.scale(2) * deadbandAxis(axisValue(latestJoy_, velocityAxisConfig_.height), velocityAxisConfig_.deadband);
    command(3) = velocityAxisConfig_.scale(3) * deadbandAxis(axisValue(latestJoy_, velocityAxisConfig_.yaw), velocityAxisConfig_.deadband);
    return command;
  }

  // --------------------------------------------------------------------------
  // TF Targets
  // --------------------------------------------------------------------------

  PicoTargetSnapshot snapshotTargets() {
    PicoTargetSnapshot targets;
    if (fullIkConfig_.use_anchor_relative_targets && !fullIkConfig_.target_anchor_frame.empty()) {
      const std::optional<Eigen::Affine3d> worldToAnchor = lookupAnchorWorldTarget();
      for (const full_ik_solver::Side side : full_ik_solver::allSides()) {
        const std::string& handFrame = fullIkConfig_.handTargetFrame(side);
        const std::string& elbowFrame = fullIkConfig_.elbowTargetFrame(side);
        const size_t index = full_ik_solver::sideIndex(side);

        targets.handForIk[index] = lookupHeldAnchorTarget(handFrame, heldHandAnchorTargets_[index]);
        targets.elbowForIk[index] = lookupHeldAnchorTarget(elbowFrame, heldElbowAnchorTargets_[index]);
        if (!targets.handForIk[index].has_value() && fallbackTargetsEnabled_) {
          targets.handForIk[index] = fallbackAnchorTarget(side, worldToAnchor);
        }
        targets.hand[index] = composeWorldTarget(worldToAnchor, targets.handForIk[index]);
        targets.elbow[index] = composeWorldTarget(worldToAnchor, targets.elbowForIk[index]);
        if (!targets.hand[index].has_value() && fallbackTargetsEnabled_) {
          targets.hand[index] = fallbackWorldTarget(side);
        }
      }
      return targets;
    }

    for (const full_ik_solver::Side side : full_ik_solver::allSides()) {
      const std::string& handFrame = fullIkConfig_.handTargetFrame(side);
      const std::string& elbowFrame = fullIkConfig_.elbowTargetFrame(side);
      targets.hand[full_ik_solver::sideIndex(side)] = lookupWorldVisibleTarget(handFrame);
      targets.elbow[full_ik_solver::sideIndex(side)] = lookupWorldVisibleTarget(elbowFrame);
      targets.handForIk[full_ik_solver::sideIndex(side)] = lookupIkTarget(handFrame);
      targets.elbowForIk[full_ik_solver::sideIndex(side)] = lookupIkTarget(elbowFrame);
      if (!targets.hand[full_ik_solver::sideIndex(side)].has_value() && fallbackTargetsEnabled_) {
        targets.hand[full_ik_solver::sideIndex(side)] = fallbackWorldTarget(side);
        targets.handForIk[full_ik_solver::sideIndex(side)] = targets.hand[full_ik_solver::sideIndex(side)];
      }
    }
    return targets;
  }

  static Eigen::Affine3d fallbackWorldTarget(full_ik_solver::Side side) {
    Eigen::Affine3d target = Eigen::Affine3d::Identity();
    target.translation() = Eigen::Vector3d(0.25, side == full_ik_solver::Side::Left ? 0.25 : -0.25, 0.95);
    return target;
  }

  static std::optional<Eigen::Affine3d> fallbackAnchorTarget(
      full_ik_solver::Side side,
      const std::optional<Eigen::Affine3d>& worldToAnchor) {
    if (!worldToAnchor.has_value()) {
      return std::nullopt;
    }
    return worldToAnchor.value().inverse() * fallbackWorldTarget(side);
  }

  std::optional<Eigen::Affine3d> lookupHeldAnchorTarget(
      const std::string& frame,
      std::optional<Eigen::Affine3d>& heldTarget) {
    const std::optional<Eigen::Affine3d> liveTarget = lookupAnchorTarget(frame);
    if (liveTarget.has_value()) {
      heldTarget = liveTarget;
    }
    return heldTarget;
  }

  static std::optional<Eigen::Affine3d> composeWorldTarget(
      const std::optional<Eigen::Affine3d>& worldToAnchor,
      const std::optional<Eigen::Affine3d>& anchorToTarget) {
    if (!worldToAnchor.has_value() || !anchorToTarget.has_value()) {
      return std::nullopt;
    }
    return worldToAnchor.value() * anchorToTarget.value();
  }

  std::optional<Eigen::Affine3d> lookupWorldVisibleTarget(const std::string& frame) const {
    if (fullIkConfig_.use_anchor_relative_targets && !fullIkConfig_.target_anchor_frame.empty()) {
      const std::optional<Eigen::Affine3d> anchoredTarget = lookupWorldFromAnchorTarget(frame);
      if (anchoredTarget.has_value()) {
        return anchoredTarget;
      }
    }

    return lookupWorldTarget(frame);
  }

  std::optional<Eigen::Affine3d> lookupIkTarget(const std::string& frame) const {
    if (fullIkConfig_.use_anchor_relative_targets && !fullIkConfig_.target_anchor_frame.empty()) {
      return lookupAnchorTarget(frame);
    }
    return lookupWorldTarget(frame);
  }

  std::optional<Eigen::Affine3d> lookupWorldFromAnchorTarget(const std::string& frame) const {
    try {
      const std::optional<Eigen::Affine3d> anchorToTarget = lookupAnchorTarget(frame);
      if (!anchorToTarget.has_value()) {
        return std::nullopt;
      }

      const geometry_msgs::msg::TransformStamped worldToAnchor =
          tfBuffer_.lookupTransform(fullIkConfig_.world_frame, fullIkConfig_.target_anchor_frame, tf2::TimePointZero);
      if (!isFreshTransform(worldToAnchor)) {
        return std::nullopt;
      }

      return transformMsgToEigen(worldToAnchor) * anchorToTarget.value();
    } catch (const tf2::TransformException&) {
      return std::nullopt;
    }
  }

  std::optional<Eigen::Affine3d> lookupAnchorWorldTarget() const {
    try {
      const geometry_msgs::msg::TransformStamped worldToAnchor =
          tfBuffer_.lookupTransform(fullIkConfig_.world_frame, fullIkConfig_.target_anchor_frame, tf2::TimePointZero);
      if (!isFreshTransform(worldToAnchor)) {
        return std::nullopt;
      }
      return transformMsgToEigen(worldToAnchor);
    } catch (const tf2::TransformException&) {
      return std::nullopt;
    }
  }

  std::optional<Eigen::Affine3d> lookupAnchorTarget(const std::string& frame) const {
    try {
      const geometry_msgs::msg::TransformStamped anchorToTarget =
          tfBuffer_.lookupTransform(fullIkConfig_.target_anchor_frame, frame, tf2::TimePointZero);
      if (!isFreshTransform(anchorToTarget)) {
        return std::nullopt;
      }
      return transformMsgToEigen(anchorToTarget);
    } catch (const tf2::TransformException&) {
      return std::nullopt;
    }
  }

  std::optional<Eigen::Affine3d> lookupWorldTarget(const std::string& frame) const {
    try {
      const geometry_msgs::msg::TransformStamped tf = tfBuffer_.lookupTransform(fullIkConfig_.world_frame, frame, tf2::TimePointZero);
      if (!isFreshTransform(tf)) {
        return std::nullopt;
      }
      return transformMsgToEigen(tf);
    } catch (const tf2::TransformException&) {
      return std::nullopt;
    }
  }

  bool isFreshTransform(const geometry_msgs::msg::TransformStamped& tf) const {
    if (tf.header.stamp.sec == 0 && tf.header.stamp.nanosec == 0) {
      return true;
    }
    const rclcpp::Time stamp(tf.header.stamp, node_.get_clock()->get_clock_type());
    return (node_.now() - stamp).seconds() <= fullIkConfig_.target_timeout_s;
  }

  // --------------------------------------------------------------------------
  // Setup And Helpers
  // --------------------------------------------------------------------------

  void declareVelocityParameters() {
    velocityAxisConfig_.vx = declaredAxis(node_, "pico_velocity.axis.vx", velocityAxisConfig_.vx);
    velocityAxisConfig_.vy = declaredAxis(node_, "pico_velocity.axis.vy", velocityAxisConfig_.vy);
    velocityAxisConfig_.height = declaredAxis(node_, "pico_velocity.axis.height", velocityAxisConfig_.height);
    velocityAxisConfig_.yaw = declaredAxis(node_, "pico_velocity.axis.yaw", velocityAxisConfig_.yaw);
    velocityAxisConfig_.scale(0) = declareAndGet<double>(node_, "pico_velocity.scale.vx", 0.35);
    velocityAxisConfig_.scale(1) = declareAndGet<double>(node_, "pico_velocity.scale.vy", 0.35);
    velocityAxisConfig_.scale(2) = declareAndGet<double>(node_, "pico_velocity.scale.height", 0.0);
    velocityAxisConfig_.scale(3) = declareAndGet<double>(node_, "pico_velocity.scale.yaw", 0.8);
    velocityAxisConfig_.deadband = declareAndGet<double>(node_, "pico_velocity.deadband", velocityAxisConfig_.deadband);
    velocityAxisConfig_.staleTimeout =
        declareAndGet<double>(node_, "pico_velocity.stale_timeout_s", fullIkConfig_.target_timeout_s);
    if (!std::isfinite(velocityAxisConfig_.staleTimeout) || velocityAxisConfig_.staleTimeout < 0.0) {
      throw std::runtime_error("pico_velocity.stale_timeout_s must be non-negative and finite");
    }
  }

  void initializeJointSeeds(const vector_t& initialState, const std::vector<std::string>& mpcJointNames) {
    const std::unordered_map<std::string, double> initialJointValues = mpcInitialJointMap(initialState, mpcJointNames);

    for (const full_ik_solver::Side side : full_ik_solver::allSides()) {
      latestJointSeed_.leg(side) = fullIkConfig_.initialLegPositions(side);
      latestJointSeed_.arm(side).assign(fullIkConfig_.armParams(side).joint_names.size(), 0.0);
      updateSubset(fullIkConfig_.legParams(side).joint_names, initialJointValues, latestJointSeed_.leg(side));
      updateSubset(fullIkConfig_.armParams(side).joint_names, initialJointValues, latestJointSeed_.arm(side));
    }
  }

  void updateSubset(const std::vector<std::string>& names,
                    const std::unordered_map<std::string, double>& values,
                    std::vector<double>& output) const {
    if (output.size() != names.size()) {
      output.assign(names.size(), 0.0);
    }
    for (size_t i = 0; i < names.size(); ++i) {
      const std::unordered_map<std::string, double>::const_iterator it = values.find(names[i]);
      if (it != values.end()) {
        output[i] = it->second;
      }
    }
  }

  rclcpp::Node& node_;
  full_ik_solver::FullIkConfig fullIkConfig_;
  std::shared_ptr<FullIkBufferedReference> fullIkReferencePtr_;
  ReferenceTimeSource referenceTimeSource_ = ReferenceTimeSource::RosClock;
  std::shared_ptr<std::atomic<double>> mpcObservationTime_;
  PicoTargetVisualizer targetVisualizer_;
  PicoInputMonitor inputMonitor_;

  mutable std::mutex inputMutex_;
  sensor_msgs::msg::Joy latestJoy_;
  full_ik_solver::JointState latestJointSeed_;
  std::chrono::steady_clock::time_point lastJoyWallTime_;
  rclcpp::Time lastJointStateTime_;
  bool receivedJoy_ = false;
  bool receivedJointState_ = false;

  VelocityAxisConfig velocityAxisConfig_;
  full_ik_solver::PicoButtonReceiver buttonReceiver_;
  bool fallbackTargetsEnabled_ = true;
  full_ik_solver::OptionalPoseSet heldHandAnchorTargets_;
  full_ik_solver::OptionalPoseSet heldElbowAnchorTargets_;

  mutable tf2_ros::Buffer tfBuffer_;
  tf2_ros::TransformListener tfListener_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joySub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr jointStateSub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

// UlhIntegratedMpcMujocoLoop owns the shared-memory runtime path:
// MuJoCo state snapshot -> MPC/MRT observation -> G1 inverse dynamics + 2WD2WS QP
// -> one complete backend JointCmd. MuJoCo time is authoritative; wall time only schedules loops.
class UlhIntegratedMpcMujocoLoop final {
 public:
  struct Config {
    std::string taskFile;
    std::string modelPath;
    std::string pdConfigPath;
    std::string monitorConfigPath;
    std::string qpConfigPath;
    std::string modelInfoPath;
    double physicsRateHz = 2000.0;
    double controlRateHz = 500.0;
    double mpcRateHz = 50.0;
    double visualizerRateHz = 150.0;
    double mpcTrajectoryVisualizerRateHz = 20.0;
    double runtimeRateScale = 1.0;
    double policyLookahead = 0.005;
    bool enableMpcCommand = true;
    bool enableFeedforwardCommand = true;
    bool enableMpcTrajectoryVisualization = true;
    bool initializeQposFromPdDefaults = true;
    PlanarVelocityCommandFilterConfig wheelCommandFilter;
    WheelCommandZeroGateConfig wheelCommandZeroGate;
    ContactVelocityServoConfig contactVelocityServo;
    std::string jointStatesTopic = "joint_states";
    std::string worldFrame = "world";
    std::string baseFrame = "pelvis";
    std::string leftContactFrame = "foot_l_contact";
    std::string rightContactFrame = "foot_r_contact";
    std::string leftWheelLocalFrame = "left_ulh_attach_link";
    std::string rightWheelLocalFrame = "right_ulh_attach_link";
  };

  UlhIntegratedMpcMujocoLoop(rclcpp::Node::SharedPtr node,
                             Config config,
                             WBMpcSlidingContactInterface& interface,
                             SqpMpc& mpc,
                             std::shared_ptr<FullIkBufferedReference> fullIkReferencePtr,
                             std::shared_ptr<std::atomic<double>> mpcObservationTime)
      : node_(std::move(node)),
        config_(std::move(config)),
        interface_(interface),
        mpcMrtInterface_(mpc),
        mpcRobotModel_(interface_.getMpcRobotModel()),
        fullIkReferencePtr_(std::move(fullIkReferencePtr)),
        mpcObservationTime_(std::move(mpcObservationTime)),
        pdConfig_(loadIntegratedPdConfig(config_.pdConfigPath)),
        qpConfig_(loadUlhQpConfig(config_.qpConfigPath, config_.modelInfoPath)),
        leftWheelController_(qpConfig_.controllerConfig),
        rightWheelController_(qpConfig_.controllerConfig),
        nominalNormalForcePerWheel_(0.5 * qpConfig_.wheelFootMass * qpConfig_.gravity),
        backend_(std::make_unique<ulh_robot_backend::MujocoSimulatorThread>(
            config_.modelPath, config_.pdConfigPath, config_.monitorConfigPath, node_, config_.physicsRateHz,
            config_.controlRateHz, config_.runtimeRateScale, config_.initializeQposFromPdDefaults)) {
    if (fullIkReferencePtr_ == nullptr) {
      throw std::invalid_argument("UlhIntegratedMpcMujocoLoop requires a full IK reference");
    }
    if (mpcObservationTime_ == nullptr) {
      throw std::invalid_argument("UlhIntegratedMpcMujocoLoop requires a shared MPC observation time");
    }
    validateWheelCommandFilterConfig();
    validateWheelCommandZeroGateConfig();
    validateContactVelocityServoConfig();
    validateMpcTrajectoryVisualizationConfig();
    validateWheelVelocityFrames();
    initializeJointMaps();
    initializeTorquePublishers();
    visualizer_ = std::make_unique<ulh_robot_backend::VisualizerThread>(
        *backend_, node_, config_.visualizerRateHz, config_.jointStatesTopic, config_.worldFrame, config_.baseFrame);
    if (config_.enableMpcTrajectoryVisualization) {
      mpcTrajectoryVisualizer_ = std::make_unique<HumanoidVisualizer>(
          config_.taskFile, interface_.getPinocchioInterface(), interface_.getMpcRobotModel(), node_,
          config_.mpcTrajectoryVisualizerRateHz);
    }
  }

  ~UlhIntegratedMpcMujocoLoop() {
    stop();
  }

  UlhIntegratedMpcMujocoLoop(const UlhIntegratedMpcMujocoLoop&) = delete;
  UlhIntegratedMpcMujocoLoop& operator=(const UlhIntegratedMpcMujocoLoop&) = delete;

  void run() {
    initialObservationReady_.store(false, std::memory_order_release);
    backend_->start();
    const InitialBackendObservation initialObservation = waitForInitialBackendObservation();
    initializeMrtFromInitialObservation(initialObservation);
    visualizer_->start();

    stopRequested_.store(false);
    solverWorker_ = std::jthread(&UlhIntegratedMpcMujocoLoop::solverLoop, this);
    controlWorker_ = std::jthread(&UlhIntegratedMpcMujocoLoop::controlLoop, this);

    RCLCPP_INFO(node_->get_logger(),
                "ULH integrated MPC/MuJoCo runtime started: mujoco=%.1fHz control=%.1fHz mpc=%.1fHz visualizer=%.1fHz "
                "mpc_traj_viz=%s@%.1fHz mpc_cmd=%s feedforward=%s qpos_from_pd_defaults=%s "
                "wheel_cmd_filter=%s cutoff=%.3fHz lin_slew=%.3f yaw_slew=%.3f wheel_zero_gate=%s threshold=%.3f "
                "joint_states='%s' base_tf='%s->%s' wheel_cmd_frames='%s->%s,%s->%s'",
                config_.physicsRateHz, config_.controlRateHz, config_.mpcRateHz, config_.visualizerRateHz,
                config_.enableMpcTrajectoryVisualization ? "on" : "off", config_.mpcTrajectoryVisualizerRateHz,
                config_.enableMpcCommand ? "on" : "off", config_.enableFeedforwardCommand ? "on" : "off",
                config_.initializeQposFromPdDefaults ? "on" : "off",
                config_.wheelCommandFilter.enabled ? "on" : "off", config_.wheelCommandFilter.cutoffHz,
                config_.wheelCommandFilter.maxLinearAcceleration, config_.wheelCommandFilter.maxYawAcceleration,
                config_.wheelCommandZeroGate.enabled ? "on" : "off", config_.wheelCommandZeroGate.commandNormThreshold,
                config_.jointStatesTopic.c_str(), config_.worldFrame.c_str(), config_.baseFrame.c_str(),
                config_.leftContactFrame.c_str(), config_.leftWheelLocalFrame.c_str(), config_.rightContactFrame.c_str(),
                config_.rightWheelLocalFrame.c_str());
    if (!config_.enableMpcCommand && config_.enableFeedforwardCommand) {
      RCLCPP_WARN(node_->get_logger(), "ulh_mujoco.enable_feedforward is true but MPC command is disabled; feedforward torque will be held at zero.");
    }
  }

  void stop() {
    stopRequested_.store(true);
    if (controlWorker_.joinable()) {
      controlWorker_.join();
    }
    if (solverWorker_.joinable()) {
      solverWorker_.join();
    }
    if (visualizer_) {
      visualizer_->stop();
    }
    if (backend_) {
      backend_->stop();
    }
  }

  void rethrowWorkerException() const {
    backend_->rethrowWorkerException();
    if (visualizer_) {
      visualizer_->rethrowWorkerException();
    }
    std::lock_guard<std::mutex> lock(workerExceptionMutex_);
    if (workerException_ != nullptr) {
      std::rethrow_exception(workerException_);
    }
  }

 private:
  struct PolicySample {
    vector_t state;
    vector_t input;
    double time = 0.0;
    bool fromPolicy = false;
  };

  struct ContactTwistWorld {
    vector3_t linear = vector3_t::Zero();
    vector3_t angular = vector3_t::Zero();
  };

  struct ContactPosePlanar {
    vector2_t xy = vector2_t::Zero();
    double yaw = 0.0;
  };

  struct ContactServoOutput {
    ContactTwistWorld correction;
    vector2_t positionError = vector2_t::Zero();
    double yawError = 0.0;
    bool targetAvailable = false;
    bool active = false;
  };

  struct WheelContactCommand {
    ulh_robot_backend::PlanarVelocity rawLocal;
    ulh_robot_backend::PlanarVelocity servoLocal;
    ulh_robot_backend::PlanarVelocity correctedLocal;
    ulh_robot_backend::PlanarAcceleration accelerationLocal;
    ulh_robot_backend::PlanarForce planarForceLocal;
    ContactServoOutput servo;
  };

  struct TorqueComponents {
    std::vector<std::string> jointNames;
    std::vector<double> total;
    std::vector<double> pd;
    std::vector<double> feedforward;
  };

  struct InitialBackendObservation {
    ulh_robot_backend::JointStates jointStates;
    ulh_robot_backend::BaseState baseState;
    SystemObservation observation;
  };

  void initializeJointMaps() {
    backendJointNames_ = backend_->getJointNames();
    backendJointIndexByName_.reserve(backendJointNames_.size());
    for (std::size_t i = 0; i < backendJointNames_.size(); ++i) {
      backendJointIndexByName_[backendJointNames_[i]] = i;
    }
    for (const std::string& jointName : interface_.modelSettings().mpcModelJointNames) {
      if (backendJointIndexByName_.find(jointName) == backendJointIndexByName_.end()) {
        throw std::runtime_error("MPC joint is absent from MuJoCo backend: " + jointName);
      }
    }
    for (const std::string& jointName : backendJointNames_) {
      if (pdConfig_.gainsByJoint.find(jointName) == pdConfig_.gainsByJoint.end()) {
        RCLCPP_WARN(node_->get_logger(), "No PD/limit entry for '%s' in %s; using zero gains and unlimited monitor margin",
                    jointName.c_str(), config_.pdConfigPath.c_str());
      }
    }
  }

  void initializeTorquePublishers() {
    if (!pdConfig_.monitor.enabled) {
      return;
    }
    const rclcpp::QoS qos(rclcpp::KeepLast(pdConfig_.monitor.qosDepth));
    torqueTotalPublisher_ = node_->create_publisher<sensor_msgs::msg::JointState>(pdConfig_.monitor.totalTopic, qos);
    torquePdPublisher_ = node_->create_publisher<sensor_msgs::msg::JointState>(pdConfig_.monitor.pdTopic, qos);
    torqueFeedforwardPublisher_ = node_->create_publisher<sensor_msgs::msg::JointState>(pdConfig_.monitor.feedforwardTopic, qos);
    torqueMarginPublisher_ = node_->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(pdConfig_.monitor.marginTopic, qos);
  }

  void validateWheelCommandFilterConfig() const {
    const auto& filter = config_.wheelCommandFilter;
    if (!filter.enabled) {
      return;
    }
    if (!std::isfinite(filter.cutoffHz) || filter.cutoffHz < 0.0 ||
        !std::isfinite(filter.maxLinearAcceleration) || filter.maxLinearAcceleration <= 0.0 ||
        !std::isfinite(filter.maxYawAcceleration) || filter.maxYawAcceleration <= 0.0) {
      throw std::runtime_error("ulh_mujoco.wheel_cmd_filter contains an invalid value");
    }
  }

  void validateWheelCommandZeroGateConfig() const {
    if (config_.wheelCommandZeroGate.enabled &&
        (!std::isfinite(config_.wheelCommandZeroGate.commandNormThreshold) ||
         config_.wheelCommandZeroGate.commandNormThreshold < 0.0)) {
      throw std::runtime_error("ulh_mujoco.wheel_cmd_zero_gate.command_norm_threshold must be non-negative and finite");
    }
  }

  void validateContactVelocityServoConfig() const {
    const auto& servo = config_.contactVelocityServo;
    if (!servo.enabled) {
      return;
    }
    if (!std::isfinite(servo.xyKp) || servo.xyKp < 0.0 ||
        !std::isfinite(servo.yawKp) || servo.yawKp < 0.0 ||
        !std::isfinite(servo.maxXySpeed) || servo.maxXySpeed < 0.0 ||
        !std::isfinite(servo.maxYawRate) || servo.maxYawRate < 0.0 ||
        !std::isfinite(servo.deadbandXy) || servo.deadbandXy < 0.0 ||
        !std::isfinite(servo.deadbandYaw) || servo.deadbandYaw < 0.0) {
      throw std::runtime_error("ulh_mujoco.contact_velocity_servo contains an invalid value");
    }
  }

  void validateMpcTrajectoryVisualizationConfig() const {
    if (config_.enableMpcTrajectoryVisualization &&
        (!std::isfinite(config_.mpcTrajectoryVisualizerRateHz) || config_.mpcTrajectoryVisualizerRateHz <= 0.0)) {
      throw std::runtime_error("ulh_mujoco.mpc_trajectory_visualization.rate_hz must be positive and finite");
    }
  }

  void validateWheelVelocityFrames() const {
    const auto& model = interface_.getPinocchioInterface().getModel();
    validatePinocchioFrame(model, config_.leftContactFrame, "left MPC contact frame");
    validatePinocchioFrame(model, config_.rightContactFrame, "right MPC contact frame");
    validatePinocchioFrame(model, config_.leftWheelLocalFrame, "left 2WD2WS local command frame");
    validatePinocchioFrame(model, config_.rightWheelLocalFrame, "right 2WD2WS local command frame");
  }

  static void validatePinocchioFrame(const pinocchio::Model& model, const std::string& frameName, const std::string& label) {
    if (frameName.empty()) {
      throw std::runtime_error(label + " is empty");
    }
    if (model.getFrameId(frameName) == model.frames.size()) {
      throw std::runtime_error(label + " is absent from the MPC Pinocchio model: " + frameName);
    }
  }

  InitialBackendObservation waitForInitialBackendObservation() {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    ulh_robot_backend::JointStates jointStates;
    ulh_robot_backend::BaseState baseState;
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      if (backend_->getRobotStates(jointStates, baseState)) {
        InitialBackendObservation initialObservation{jointStates, baseState, makeObservation(jointStates, baseState)};
        if (!std::isfinite(initialObservation.observation.time)) {
          throw std::runtime_error("Initial MuJoCo observation has non-finite timestamp");
        }
        return initialObservation;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    throw std::runtime_error("Timed out waiting for initial MuJoCo backend state");
  }

  void initializeMrtFromInitialObservation(const InitialBackendObservation& initialObservation) {
    currentObservation_ = initialObservation.observation;
    mpcMrtInterface_.setCurrentObservation(currentObservation_);
    publishMpcObservationTime(currentObservation_.time);
    initialObservationReady_.store(true, std::memory_order_release);
    logInitialObservation(initialObservation);
  }

  void publishMpcObservationTime(double time) const {
    if (std::isfinite(time)) {
      mpcObservationTime_->store(time, std::memory_order_release);
    }
  }

  void logInitialObservation(const InitialBackendObservation& initialObservation) const {
    Eigen::Quaterniond baseOrientation(initialObservation.baseState.orientation[0], initialObservation.baseState.orientation[1],
                                       initialObservation.baseState.orientation[2], initialObservation.baseState.orientation[3]);
    if (baseOrientation.norm() < 1.0e-9) {
      baseOrientation = Eigen::Quaterniond::Identity();
    }
    const vector3_t baseRpy = quaternionToEulerZYX(baseOrientation.normalized());
    RCLCPP_INFO(node_->get_logger(),
                "MRT initial observation locked from MuJoCo: t=%.6f mode=%d base_xyz=[%.3f %.3f %.3f] "
                "base_rpy_zyx=[%.3f %.3f %.3f] mpc_joints=%zu backend_joints=%zu sample_q={%s}",
                currentObservation_.time, static_cast<int>(currentObservation_.mode), initialObservation.baseState.position[0],
                initialObservation.baseState.position[1], initialObservation.baseState.position[2], baseRpy.x(), baseRpy.y(), baseRpy.z(),
                interface_.modelSettings().mpcModelJointNames.size(), initialObservation.jointStates.joint_names.size(),
                initialJointSample(initialObservation.jointStates).c_str());
  }

  std::string initialJointSample(const ulh_robot_backend::JointStates& jointStates) const {
    const std::unordered_map<std::string, std::size_t> stateIndexByName = makeStateIndexMap(jointStates);
    std::ostringstream stream;
    const std::size_t sampleCount = std::min<std::size_t>(6, interface_.modelSettings().mpcModelJointNames.size());
    for (std::size_t i = 0; i < sampleCount; ++i) {
      const std::string& jointName = interface_.modelSettings().mpcModelJointNames[i];
      const auto stateIt = stateIndexByName.find(jointName);
      if (i > 0) {
        stream << ", ";
      }
      stream << jointName << "=";
      if (stateIt == stateIndexByName.end() || stateIt->second >= jointStates.joint_position.size()) {
        stream << "missing";
      } else {
        stream << std::fixed << std::setprecision(3) << jointStates.joint_position[stateIt->second];
      }
    }
    return stream.str();
  }

  SystemObservation makeObservation(const ulh_robot_backend::JointStates& jointStates,
                                    const ulh_robot_backend::BaseState& baseState) {
    SystemObservation observation;
    observation.time = jointStates.observation_timestamp;
    observation.state = vector_t::Zero(mpcRobotModel_.getStateDim());
    observation.input = vector_t::Zero(mpcRobotModel_.getInputDim());

    mpcRobotModel_.setBasePosition(
        observation.state, vector3_t(baseState.position[0], baseState.position[1], baseState.position[2]));
    Eigen::Quaterniond baseOrientation(baseState.orientation[0], baseState.orientation[1], baseState.orientation[2], baseState.orientation[3]);
    if (baseOrientation.norm() < 1.0e-9) {
      baseOrientation = Eigen::Quaterniond::Identity();
    }
    mpcRobotModel_.setBaseOrientationEulerZYX(observation.state, quaternionToEulerZYX(baseOrientation.normalized()));
    mpcRobotModel_.setBaseLinearVelocity(
        observation.state, vector3_t(baseState.linear_velocity[0], baseState.linear_velocity[1], baseState.linear_velocity[2]));
    mpcRobotModel_.setBaseOrientationEulerZYXDerivatives(
        observation.state,
        getEulerAnglesZyxDerivativesFromLocalAngularVelocity<scalar_t>(
            mpcRobotModel_.getBaseOrientationEulerZYX(observation.state),
            vector3_t(baseState.angular_velocity[0], baseState.angular_velocity[1], baseState.angular_velocity[2])));

    const std::unordered_map<std::string, std::size_t> stateIndexByName = makeStateIndexMap(jointStates);
    vector_t jointPositions = vector_t::Zero(interface_.modelSettings().mpc_joint_dim);
    vector_t jointVelocities = vector_t::Zero(interface_.modelSettings().mpc_joint_dim);
    for (std::size_t i = 0; i < interface_.modelSettings().mpcModelJointNames.size(); ++i) {
      const std::string& jointName = interface_.modelSettings().mpcModelJointNames[i];
      const auto jointIt = stateIndexByName.find(jointName);
      if (jointIt == stateIndexByName.end()) {
        throw std::runtime_error("Backend state is missing MPC joint: " + jointName);
      }
      const std::size_t backendIndex = jointIt->second;
      if (backendIndex >= jointStates.joint_position.size()) {
        throw std::runtime_error("Backend state is missing position for MPC joint: " + jointName);
      }
      if (backendIndex >= jointStates.joint_velocity.size()) {
        throw std::runtime_error("Backend state is missing velocity for MPC joint: " + jointName);
      }
      jointPositions(static_cast<Eigen::Index>(i)) = jointStates.joint_position[backendIndex];
      jointVelocities(static_cast<Eigen::Index>(i)) = jointStates.joint_velocity[backendIndex];
    }
    mpcRobotModel_.setJointAngles(observation.state, jointPositions);
    mpcRobotModel_.setJointVelocities(observation.state, observation.input, jointVelocities);

    contact_flag_t contactFlags;
    contactFlags.fill(true);
    observation.mode = stanceLeg2ModeNumber(contactFlags);
    return observation;
  }

  std::unordered_map<std::string, std::size_t> makeStateIndexMap(const ulh_robot_backend::JointStates& jointStates) const {
    std::unordered_map<std::string, std::size_t> indexByName;
    indexByName.reserve(jointStates.joint_names.size());
    for (std::size_t i = 0; i < jointStates.joint_names.size(); ++i) {
      indexByName[jointStates.joint_names[i]] = i;
    }
    return indexByName;
  }

  PolicySample samplePolicy() {
    PolicySample sample;
    sample.time = currentObservation_.time + config_.policyLookahead;
    if (mpcMrtInterface_.initialPolicyReceived()) {
      size_t policyMode = 0;
      mpcMrtInterface_.evaluatePolicy(sample.time, currentObservation_.state, sample.state, sample.input, policyMode);
      sample.fromPolicy = true;
      return sample;
    }

    sample.time = currentObservation_.time;
    sample.state = currentObservation_.state;
    sample.input = weightCompensatingInput(interface_.getPinocchioInterface(), {true, true}, interface_.getMpcRobotModel());
    sample.fromPolicy = false;
    return sample;
  }

  void solverLoop() {
    try {
      if (!initialObservationReady_.load(std::memory_order_acquire)) {
        throw std::runtime_error("Refusing to reset MRT before the first MuJoCo observation is initialized");
      }
      RCLCPP_INFO(node_->get_logger(), "Resetting MRT from MuJoCo initial observation at t=%.6f", currentObservation_.time);
      mpcMrtInterface_.resetMpcNode(currentObservationToResetTrajectory(currentObservation_));
      const std::chrono::nanoseconds period = periodFromRate(config_.mpcRateHz, "mpc_rate_hz");
      auto nextWakeup = std::chrono::steady_clock::now();
      while (rclcpp::ok() && !stopRequested_.load()) {
        mpcMrtInterface_.advanceMpc();
        if (!mpcMrtInterface_.updatePolicy()) {
          throw std::runtime_error("MPC failed to update policy");
        }
        nextWakeup += period;
        std::this_thread::sleep_until(nextWakeup);
      }
    } catch (...) {
      recordWorkerException();
    }
  }

  void controlLoop() {
    try {
      const std::chrono::nanoseconds period = periodFromRate(config_.controlRateHz, "control_rate_hz");
      auto nextWakeup = std::chrono::steady_clock::now();
      double lastControlTime = std::numeric_limits<double>::quiet_NaN();
      while (rclcpp::ok() && !stopRequested_.load()) {
        ulh_robot_backend::JointStates jointStates;
        ulh_robot_backend::BaseState baseState;
        if (backend_->getRobotStates(jointStates, baseState)) {
          currentObservation_ = makeObservation(jointStates, baseState);
          mpcMrtInterface_.setCurrentObservation(currentObservation_);
          publishMpcObservationTime(currentObservation_.time);

          const double dt = std::isfinite(lastControlTime) ? std::clamp(currentObservation_.time - lastControlTime, 1.0e-4, 0.05) :
                                                             1.0 / config_.controlRateHz;
          lastControlTime = currentObservation_.time;
          const PolicySample policy = samplePolicy();
          const TorqueComponents components = composeCommand(jointStates, policy, dt);
          publishCommand(components, currentObservation_.time);
          publishMpcTrajectoryVisualization();
        }

        backend_->rethrowWorkerException();
        nextWakeup += period;
        std::this_thread::sleep_until(nextWakeup);
      }
    } catch (...) {
      recordWorkerException();
    }
  }

  void publishMpcTrajectoryVisualization() {
    if (!mpcTrajectoryVisualizer_ || !mpcMrtInterface_.initialPolicyReceived()) {
      return;
    }
    mpcTrajectoryVisualizer_->update(currentObservation_, mpcMrtInterface_.getPolicy(), mpcMrtInterface_.getCommand());
  }

  TorqueComponents composeCommand(const ulh_robot_backend::JointStates& jointStates, const PolicySample& policy, double dt) {
    TorqueComponents components;
    components.jointNames = backendJointNames_;
    components.total.assign(backendJointNames_.size(), 0.0);
    components.pd.assign(backendJointNames_.size(), 0.0);
    components.feedforward.assign(backendJointNames_.size(), 0.0);

    ulh_robot_backend::JointCmd command = backend_->getDefaultJointCmd();
    command.joint_names = backendJointNames_;
    if (command.joint_position.size() != backendJointNames_.size()) {
      command.joint_position.assign(backendJointNames_.size(), 0.0);
    }
    if (command.joint_velocity.size() != backendJointNames_.size()) {
      command.joint_velocity.assign(backendJointNames_.size(), 0.0);
    }
    command.joint_torque.assign(backendJointNames_.size(), 0.0);

    const std::unordered_map<std::string, std::size_t> stateIndexByName = makeStateIndexMap(jointStates);
    const bool useFeedforward = config_.enableMpcCommand && config_.enableFeedforwardCommand && policy.fromPolicy;
    if (config_.enableMpcCommand && config_.enableFeedforwardCommand && !policy.fromPolicy) {
      RCLCPP_WARN_THROTTLE(
          node_->get_logger(), *node_->get_clock(), 1000,
          "waiting for first MPC policy; holding upper and 2WD2WS feedforward at zero");
    }

    if (config_.enableMpcCommand) {
      const vector_t qDesired = mpcRobotModel_.getJointAngles(policy.state);
      const vector_t dqDesired = mpcRobotModel_.getJointVelocities(policy.state, policy.input);
      double squaredPositionError = 0.0;
      double worstPositionError = 0.0;
      double worstDesiredPosition = 0.0;
      double worstMeasuredPosition = 0.0;
      std::size_t positionErrorCount = 0;
      std::string worstJointName = "none";
      for (std::size_t i = 0; i < interface_.modelSettings().mpcModelJointNames.size(); ++i) {
        const std::string& jointName = interface_.modelSettings().mpcModelJointNames[i];
        const std::size_t backendIndex = backendJointIndexByName_.at(jointName);
        const double desiredPosition = qDesired(static_cast<Eigen::Index>(i));
        command.joint_position[backendIndex] = desiredPosition;
        command.joint_velocity[backendIndex] = dqDesired(static_cast<Eigen::Index>(i));

        const auto stateIt = stateIndexByName.find(jointName);
        if (stateIt != stateIndexByName.end() && stateIt->second < jointStates.joint_position.size()) {
          const double measuredPosition = jointStates.joint_position[stateIt->second];
          if (std::isfinite(desiredPosition) && std::isfinite(measuredPosition)) {
            const double positionError = desiredPosition - measuredPosition;
            squaredPositionError += positionError * positionError;
            ++positionErrorCount;
            if (std::abs(positionError) > std::abs(worstPositionError)) {
              worstPositionError = positionError;
              worstDesiredPosition = desiredPosition;
              worstMeasuredPosition = measuredPosition;
              worstJointName = jointName;
            }
          }
        }
      }

      if (positionErrorCount > 0U && std::isfinite(currentObservation_.time) &&
          currentObservation_.time - lastMpcJointCommandDiagnosticTime_ >= 1.0) {
        const double positionRmse = std::sqrt(squaredPositionError / static_cast<double>(positionErrorCount));
        RCLCPP_INFO(node_->get_logger(),
                    "mpc joint command: from_policy=%s q_rmse=%.4f worst=%s err=%.4f desired=%.4f measured=%.4f",
                    policy.fromPolicy ? "yes" : "no", positionRmse, worstJointName.c_str(), worstPositionError,
                    worstDesiredPosition, worstMeasuredPosition);
        lastMpcJointCommandDiagnosticTime_ = currentObservation_.time;
      }
    }

    if (useFeedforward) {
      const vector_t tauFeedforward = computeMpcFeedforwardTorques(policy);
      if (!tauFeedforward.allFinite()) {
        RCLCPP_WARN_THROTTLE(
            node_->get_logger(), *node_->get_clock(), 1000,
            "MPC feedforward torque contains a non-finite value; holding upper feedforward at zero for this cycle");
      } else {
        for (std::size_t i = 0; i < interface_.modelSettings().mpcModelJointNames.size(); ++i) {
          const std::string& jointName = interface_.modelSettings().mpcModelJointNames[i];
          const std::size_t backendIndex = backendJointIndexByName_.at(jointName);
          components.feedforward[backendIndex] = tauFeedforward(static_cast<Eigen::Index>(i));
        }
      }
    }

    for (const std::string& jointName : interface_.modelSettings().fixedJointNames) {
      const auto backendIt = backendJointIndexByName_.find(jointName);
      if (backendIt == backendJointIndexByName_.end()) {
        continue;
      }
      const std::size_t backendIndex = backendIt->second;
      const auto gainIt = pdConfig_.gainsByJoint.find(jointName);
      if (gainIt == pdConfig_.gainsByJoint.end()) {
        continue;
      }
      command.joint_position[backendIndex] = gainIt->second.defaultPosition;
      command.joint_velocity[backendIndex] = 0.0;
    }

    if (useFeedforward) {
      appendWheelCommand(jointStates, stateIndexByName, policy, currentObservation_.time, dt, command, components);
    }

    computePdComponents(jointStates, stateIndexByName, command, components);

    for (std::size_t i = 0; i < components.total.size(); ++i) {
      components.total[i] = components.pd[i] + components.feedforward[i];
      command.joint_torque[i] = components.feedforward[i];
    }
    backend_->setJointCmd(command);
    return components;
  }

  vector_t computeMpcFeedforwardTorques(const PolicySample& policy) {
    if (WBMpcSlidingWheelInterface* slidingWheelInterface = getSlidingWheelInterface()) {
      return computeSlidingWheelJointTorques<scalar_t>(policy.state, policy.input, interface_.getPinocchioInterface(),
                                                       slidingWheelInterface->getSlidingWheelMpcRobotModel());
    }
    return computeJointTorques<scalar_t>(policy.state, policy.input, interface_.getPinocchioInterface(), mpcRobotModel_);
  }

  void computePdComponents(const ulh_robot_backend::JointStates& jointStates,
                           const std::unordered_map<std::string, std::size_t>& stateIndexByName,
                           const ulh_robot_backend::JointCmd& command,
                           TorqueComponents& components) const {
    for (std::size_t i = 0; i < backendJointNames_.size(); ++i) {
      const std::string& jointName = backendJointNames_[i];
      const auto gainIt = pdConfig_.gainsByJoint.find(jointName);
      if (gainIt == pdConfig_.gainsByJoint.end()) {
        continue;
      }
      const double desiredPosition = i < command.joint_position.size() ? command.joint_position[i] : gainIt->second.defaultPosition;
      const double desiredVelocity = i < command.joint_velocity.size() ? command.joint_velocity[i] : 0.0;
      components.pd[i] = computePdTorque(gainIt->second, jointStates, stateIndexByName, jointName, desiredPosition, desiredVelocity);
    }
  }

  double computePdTorque(const JointCommandGain& gain,
                         const ulh_robot_backend::JointStates& jointStates,
                         const std::unordered_map<std::string, std::size_t>& stateIndexByName,
                         const std::string& jointName,
                         double desiredPosition,
                         double desiredVelocity) const {
    const auto stateIt = stateIndexByName.find(jointName);
    if (stateIt == stateIndexByName.end()) {
      return 0.0;
    }
    const std::size_t index = stateIt->second;
    const double measuredPosition = index < jointStates.joint_position.size() ? jointStates.joint_position[index] : desiredPosition;
    const double measuredVelocity = index < jointStates.joint_velocity.size() ? jointStates.joint_velocity[index] : 0.0;
    return gain.kp * (desiredPosition - measuredPosition) + gain.kd * (desiredVelocity - measuredVelocity);
  }

  void appendWheelCommand(const ulh_robot_backend::JointStates& jointStates,
                          const std::unordered_map<std::string, std::size_t>& stateIndexByName,
                          const PolicySample& policy,
                          double observationTime,
                          double dt,
                          ulh_robot_backend::JointCmd& command,
                          TorqueComponents& components) {
    const vector4_t externalBaseCommand = fullIkReferencePtr_->latestBaseVelocityCommand();
    const bool gateWheelVelocity = shouldGateWheelVelocity(externalBaseCommand);

    const WheelContactCommand leftContactCommand =
        makeWheelContactCommand(policy, currentObservation_.state, config_.leftContactFrame, config_.leftWheelLocalFrame, 0, gateWheelVelocity);
    const WheelContactCommand rightContactCommand =
        makeWheelContactCommand(policy, currentObservation_.state, config_.rightContactFrame, config_.rightWheelLocalFrame, 1, gateWheelVelocity);

    const ulh_robot_backend::PlanarVelocity leftVelocity =
        filterWheelVelocity(leftContactCommand.correctedLocal, leftWheelCommandFilter_, dt);
    const ulh_robot_backend::PlanarVelocity rightVelocity =
        filterWheelVelocity(rightContactCommand.correctedLocal, rightWheelCommandFilter_, dt);

    const auto leftInput = makeWheelInput(jointStates, stateIndexByName, leftSteeringJoints_, leftDriveJoints_, leftVelocity,
                                          leftContactCommand.accelerationLocal, leftContactCommand.planarForceLocal, dt);
    const auto rightInput = makeWheelInput(jointStates, stateIndexByName, rightSteeringJoints_, rightDriveJoints_, rightVelocity,
                                           rightContactCommand.accelerationLocal, rightContactCommand.planarForceLocal, dt);
    const auto leftOutput = leftWheelController_.compute(leftInput);
    const auto rightOutput = rightWheelController_.compute(rightInput);
    printWheelCommandDiagnostic(
        observationTime, externalBaseCommand, gateWheelVelocity, leftContactCommand, rightContactCommand, leftVelocity, rightVelocity,
        leftInput, rightInput, leftOutput, rightOutput);
    writeWheelOutput(leftOutput, leftSteeringJoints_, leftDriveJoints_, command, components);
    writeWheelOutput(rightOutput, rightSteeringJoints_, rightDriveJoints_, command, components);
  }

  bool shouldGateWheelVelocity(const vector4_t& externalBaseCommand) const {
    if (!config_.wheelCommandZeroGate.enabled) {
      return false;
    }
    const double commandNorm = planarCommandNorm(externalBaseCommand);
    return !std::isfinite(commandNorm) || commandNorm <= config_.wheelCommandZeroGate.commandNormThreshold;
  }

  void printWheelCommandDiagnostic(double observationTime,
                                   const vector4_t& externalBaseCommand,
                                   bool gateWheelVelocity,
                                   const WheelContactCommand& leftContactCommand,
                                   const WheelContactCommand& rightContactCommand,
                                   const ulh_robot_backend::PlanarVelocity& leftVelocity,
                                   const ulh_robot_backend::PlanarVelocity& rightVelocity,
                                   const ulh_robot_backend::TwoWDTwoWSControllerInput& leftInput,
                                   const ulh_robot_backend::TwoWDTwoWSControllerInput& rightInput,
                                   const ulh_robot_backend::TwoWDTwoWSControllerOutput& leftOutput,
                                   const ulh_robot_backend::TwoWDTwoWSControllerOutput& rightOutput) const {
    if (!std::isfinite(observationTime) || observationTime - lastWheelCommandDiagnosticTime_ < 1.0) {
      return;
    }
    const ulh_robot_backend::PlanarVelocity& projectedLeftVelocity = leftOutput.limited_local_velocity;
    const ulh_robot_backend::PlanarVelocity& projectedRightVelocity = rightOutput.limited_local_velocity;
    const std::array<double, 2> leftSteeringError = steeringErrors(leftInput, leftOutput);
    const std::array<double, 2> rightSteeringError = steeringErrors(rightInput, rightOutput);

    lastWheelCommandDiagnosticTime_ = observationTime;
    RCLCPP_INFO(node_->get_logger(),
                "wheel cmd gate: t=%.3f external_norm=%.4f gate=%s "
                "raw_left=(%.3f %.3f %.3f) raw_right=(%.3f %.3f %.3f) "
                "servo_left=(%.3f %.3f %.3f) servo_right=(%.3f %.3f %.3f) "
                "corrected_left=(%.3f %.3f %.3f) corrected_right=(%.3f %.3f %.3f) "
                "accel_left=(%.3f %.3f %.3f) accel_right=(%.3f %.3f %.3f) "
                "force_left=(%.3f %.3f) force_right=(%.3f %.3f) "
                "filtered_left=(%.3f %.3f %.3f) filtered_right=(%.3f %.3f %.3f) "
                "projected_left=(%.3f %.3f %.3f) projected_right=(%.3f %.3f %.3f)",
                observationTime, planarCommandNorm(externalBaseCommand), gateWheelVelocity ? "on" : "off",
                leftContactCommand.rawLocal.x, leftContactCommand.rawLocal.y, leftContactCommand.rawLocal.yaw,
                rightContactCommand.rawLocal.x, rightContactCommand.rawLocal.y, rightContactCommand.rawLocal.yaw,
                leftContactCommand.servoLocal.x, leftContactCommand.servoLocal.y, leftContactCommand.servoLocal.yaw,
                rightContactCommand.servoLocal.x, rightContactCommand.servoLocal.y, rightContactCommand.servoLocal.yaw,
                leftContactCommand.correctedLocal.x, leftContactCommand.correctedLocal.y, leftContactCommand.correctedLocal.yaw,
                rightContactCommand.correctedLocal.x, rightContactCommand.correctedLocal.y, rightContactCommand.correctedLocal.yaw,
                leftContactCommand.accelerationLocal.x, leftContactCommand.accelerationLocal.y, leftContactCommand.accelerationLocal.yaw,
                rightContactCommand.accelerationLocal.x, rightContactCommand.accelerationLocal.y, rightContactCommand.accelerationLocal.yaw,
                leftContactCommand.planarForceLocal.x, leftContactCommand.planarForceLocal.y,
                rightContactCommand.planarForceLocal.x, rightContactCommand.planarForceLocal.y,
                leftVelocity.x, leftVelocity.y, leftVelocity.yaw,
                rightVelocity.x, rightVelocity.y, rightVelocity.yaw,
                projectedLeftVelocity.x, projectedLeftVelocity.y, projectedLeftVelocity.yaw,
                projectedRightVelocity.x, projectedRightVelocity.y, projectedRightVelocity.yaw);
    RCLCPP_INFO(node_->get_logger(),
                "wheel servo/projection: left_err=(%.4f %.4f %.4f active=%s target=%s) "
                "right_err=(%.4f %.4f %.4f active=%s target=%s) "
                "left_delta=(%.3f %.3f %.3f) right_delta=(%.3f %.3f %.3f) "
                "ratio raw=(%.3f %.3f) corrected=(%.3f %.3f) filtered=(%.3f %.3f) projected=(%.3f %.3f)",
                leftContactCommand.servo.positionError.x(),
                leftContactCommand.servo.positionError.y(),
                leftContactCommand.servo.yawError,
                leftContactCommand.servo.active ? "yes" : "no",
                leftContactCommand.servo.targetAvailable ? "yes" : "no",
                rightContactCommand.servo.positionError.x(),
                rightContactCommand.servo.positionError.y(),
                rightContactCommand.servo.yawError,
                rightContactCommand.servo.active ? "yes" : "no",
                rightContactCommand.servo.targetAvailable ? "yes" : "no",
                projectedLeftVelocity.x - leftVelocity.x,
                projectedLeftVelocity.y - leftVelocity.y,
                projectedLeftVelocity.yaw - leftVelocity.yaw,
                projectedRightVelocity.x - rightVelocity.x,
                projectedRightVelocity.y - rightVelocity.y,
                projectedRightVelocity.yaw - rightVelocity.yaw,
                maxWheelSpeedRatio(leftContactCommand.rawLocal), maxWheelSpeedRatio(rightContactCommand.rawLocal),
                maxWheelSpeedRatio(leftContactCommand.correctedLocal), maxWheelSpeedRatio(rightContactCommand.correctedLocal),
                maxWheelSpeedRatio(leftVelocity), maxWheelSpeedRatio(rightVelocity),
                maxWheelSpeedRatio(projectedLeftVelocity), maxWheelSpeedRatio(projectedRightVelocity));
    RCLCPP_INFO(node_->get_logger(),
                "wheel steering: left_target=(%.3f %.3f) left_error=(%.3f %.3f) "
                "right_target=(%.3f %.3f) right_error=(%.3f %.3f)",
                leftOutput.wheel_target[0].steering,
                leftOutput.wheel_target[1].steering,
                leftSteeringError[0],
                leftSteeringError[1],
                rightOutput.wheel_target[0].steering,
                rightOutput.wheel_target[1].steering,
                rightSteeringError[0],
                rightSteeringError[1]);
  }

  static double planarCommandNorm(const vector4_t& command) {
    return std::sqrt(command(0) * command(0) + command(1) * command(1) + command(3) * command(3));
  }

  double maxWheelSpeedRatio(const ulh_robot_backend::PlanarVelocity& velocity) const {
    const auto& qp = qpConfig_.controllerConfig.qp;
    const double maxLinearSpeed = qp.max_drive_velocity * qp.wheel_radius;
    if (maxLinearSpeed <= 0.0 || !std::isfinite(maxLinearSpeed)) {
      return std::numeric_limits<double>::infinity();
    }
    const double frontLateral = velocity.y + velocity.yaw * qp.front_wheel_x;
    const double rearLateral = velocity.y + velocity.yaw * qp.rear_wheel_x;
    const double frontSpeed = std::hypot(velocity.x, frontLateral);
    const double rearSpeed = std::hypot(velocity.x, rearLateral);
    return std::max(frontSpeed, rearSpeed) / maxLinearSpeed;
  }

  static std::array<double, 2> steeringErrors(const ulh_robot_backend::TwoWDTwoWSControllerInput& input,
                                             const ulh_robot_backend::TwoWDTwoWSControllerOutput& output) {
    if (!input.have_module_state) {
      return {0.0, 0.0};
    }
    return {
        wrapAngle(output.wheel_target[0].steering - input.module_state[0].steering_position),
        wrapAngle(output.wheel_target[1].steering - input.module_state[1].steering_position)};
  }

  ulh_robot_backend::PlanarVelocity filterWheelVelocity(
      const ulh_robot_backend::PlanarVelocity& rawVelocity,
      PlanarVelocityCommandFilterState& filterState,
      double dt) const {
    if (!isFinite(rawVelocity)) {
      throw std::runtime_error("2WD2WS desired local velocity contains a non-finite value");
    }
    if (!config_.wheelCommandFilter.enabled) {
      filterState.velocity = rawVelocity;
      filterState.initialized = true;
      return rawVelocity;
    }

    if (!filterState.initialized) {
      filterState.velocity = ulh_robot_backend::PlanarVelocity{};
      filterState.initialized = true;
    }

    const double boundedDt = std::clamp(dt, 1.0e-4, 0.05);
    const double alpha = lowPassAlphaFromCutoff(config_.wheelCommandFilter.cutoffHz, boundedDt);
    ulh_robot_backend::PlanarVelocity target;
    target.x = filterState.velocity.x + alpha * (rawVelocity.x - filterState.velocity.x);
    target.y = filterState.velocity.y + alpha * (rawVelocity.y - filterState.velocity.y);
    target.yaw = filterState.velocity.yaw + alpha * (rawVelocity.yaw - filterState.velocity.yaw);

    const double maxLinearDelta = config_.wheelCommandFilter.maxLinearAcceleration * boundedDt;
    const double maxYawDelta = config_.wheelCommandFilter.maxYawAcceleration * boundedDt;
    filterState.velocity.x = approach(filterState.velocity.x, target.x, maxLinearDelta);
    filterState.velocity.y = approach(filterState.velocity.y, target.y, maxLinearDelta);
    filterState.velocity.yaw = approach(filterState.velocity.yaw, target.yaw, maxYawDelta);
    return filterState.velocity;
  }

  static bool isFinite(const ulh_robot_backend::PlanarVelocity& velocity) {
    return std::isfinite(velocity.x) && std::isfinite(velocity.y) && std::isfinite(velocity.yaw);
  }

  static bool isFinite(const ulh_robot_backend::PlanarAcceleration& acceleration) {
    return std::isfinite(acceleration.x) && std::isfinite(acceleration.y) && std::isfinite(acceleration.yaw);
  }

  static bool isFinite(const ulh_robot_backend::PlanarForce& force) {
    return std::isfinite(force.x) && std::isfinite(force.y);
  }

  static double approach(double current, double target, double maximumDelta) {
    return current + std::clamp(target - current, -maximumDelta, maximumDelta);
  }

  static double lowPassAlphaFromCutoff(double cutoffHz, double dt) {
    if (cutoffHz <= 0.0) {
      return 1.0;
    }
    constexpr double kTwoPi = 6.28318530717958647692;
    const double rc = 1.0 / (kTwoPi * cutoffHz);
    return dt / (rc + dt);
  }

  WheelContactCommand makeWheelContactCommand(const PolicySample& policy,
                                              const vector_t& measuredState,
                                              const std::string& contactFrameName,
                                              const std::string& wheelLocalFrameName,
                                              size_t contactIndex,
                                              bool gateMpcVelocity) {
    const ContactTwistWorld rawTwistWorld = mpcContactTwistInWorld(policy, contactFrameName);
    const ContactServoOutput servo = contactVelocityServoCorrection(policy.time, measuredState, contactFrameName);
    const ContactTwistWorld rawCommandTwistWorld = gateMpcVelocity ? ContactTwistWorld{} : rawTwistWorld;
    const ContactTwistWorld correctedTwistWorld =
        addContactTwists(rawCommandTwistWorld, servo.correction);

    WheelContactCommand command;
    command.rawLocal = contactTwistInMeasuredWheelLocalFrame(rawTwistWorld, measuredState, contactFrameName, wheelLocalFrameName);
    command.servoLocal = contactTwistInMeasuredWheelLocalFrame(servo.correction, measuredState, contactFrameName, wheelLocalFrameName);
    command.correctedLocal = contactTwistInMeasuredWheelLocalFrame(correctedTwistWorld, measuredState, contactFrameName, wheelLocalFrameName);
    if (!gateMpcVelocity) {
      command.accelerationLocal =
          contactPlanarAccelerationInMeasuredWheelLocalFrame(policy, measuredState, wheelLocalFrameName, contactIndex);
      command.planarForceLocal =
          contactPlanarForceInMeasuredWheelLocalFrame(policy, measuredState, wheelLocalFrameName, contactIndex);
    }
    command.servo = servo;
    return command;
  }

  ContactServoOutput contactVelocityServoCorrection(double targetTime,
                                                    const vector_t& measuredState,
                                                    const std::string& contactFrameName) {
    ContactServoOutput output;
    if (!config_.contactVelocityServo.enabled) {
      return output;
    }
    if (!mpcMrtInterface_.initialPolicyReceived()) {
      return output;
    }

    const CommandData& commandData = mpcMrtInterface_.getCommand();
    const TargetTrajectories& targetTrajectories = commandData.mpcTargetTrajectories_;
    if (targetTrajectories.stateTrajectory.empty()) {
      return output;
    }

    const vector_t targetState = targetTrajectories.getDesiredState(targetTime);
    const ContactPosePlanar targetPose = contactPosePlanar(targetState, contactFrameName);
    const ContactPosePlanar measuredPose = contactPosePlanar(measuredState, contactFrameName);

    output.targetAvailable = true;
    output.positionError = targetPose.xy - measuredPose.xy;
    output.yawError = wrapAngle(targetPose.yaw - measuredPose.yaw);

    const auto& servo = config_.contactVelocityServo;
    const vector2_t xyCommand = boundedXyServoVelocity(output.positionError, servo.xyKp, servo.deadbandXy, servo.maxXySpeed);
    const double yawCommand = boundedYawServoVelocity(output.yawError, servo.yawKp, servo.deadbandYaw, servo.maxYawRate);

    output.correction.linear.x() = xyCommand.x();
    output.correction.linear.y() = xyCommand.y();
    output.correction.angular.z() = yawCommand;
    output.active = xyCommand.norm() > 0.0 || std::abs(yawCommand) > 0.0;
    return output;
  }

  ContactPosePlanar contactPosePlanar(const vector_t& state, const std::string& contactFrameName) {
    const auto& model = interface_.getPinocchioInterface().getModel();
    const pinocchio::FrameIndex contactFrameId = model.getFrameId(contactFrameName);
    validatePinocchioFrame(model, contactFrameName, "MPC contact frame");

    pinocchio::Data data(model);
    const vector_t q = mpcRobotModel_.getGeneralizedCoordinates(state);
    pinocchio::forwardKinematics(model, data, q);
    const pinocchio::SE3 frameData = pinocchio::updateFramePlacement(model, data, contactFrameId);

    ContactPosePlanar pose;
    pose.xy.x() = frameData.translation().x();
    pose.xy.y() = frameData.translation().y();
    pose.yaw = std::atan2(frameData.rotation()(1, 0), frameData.rotation()(0, 0));
    return pose;
  }

  static ContactTwistWorld addContactTwists(const ContactTwistWorld& lhs, const ContactTwistWorld& rhs) {
    ContactTwistWorld output;
    output.linear = lhs.linear + rhs.linear;
    output.angular = lhs.angular + rhs.angular;
    return output;
  }

  static vector2_t boundedXyServoVelocity(const vector2_t& error, double gain, double deadband, double maxSpeed) {
    if (error.norm() <= deadband || gain <= 0.0 || maxSpeed <= 0.0) {
      return vector2_t::Zero();
    }

    vector2_t velocity = gain * error;
    const double speed = velocity.norm();
    if (speed > maxSpeed) {
      velocity *= maxSpeed / speed;
    }
    return velocity;
  }

  static double boundedYawServoVelocity(double error, double gain, double deadband, double maxRate) {
    if (std::abs(error) <= deadband || gain <= 0.0 || maxRate <= 0.0) {
      return 0.0;
    }
    return std::clamp(gain * error, -maxRate, maxRate);
  }

  static double wrapAngle(double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
  }

  ContactTwistWorld mpcContactTwistInWorld(const PolicySample& policy, const std::string& contactFrameName) {
    const auto& model = interface_.getPinocchioInterface().getModel();
    const pinocchio::FrameIndex contactFrameId = model.getFrameId(contactFrameName);
    validatePinocchioFrame(model, contactFrameName, "MPC contact frame");

    pinocchio::Data policyData(model);
    const vector_t q = mpcRobotModel_.getGeneralizedCoordinates(policy.state);
    const vector_t v = mpcRobotModel_.getGeneralizedVelocities(policy.state, policy.input);
    pinocchio::forwardKinematics(model, policyData, q, v);
    pinocchio::updateFramePlacements(model, policyData);
    Eigen::Matrix<scalar_t, 6, Eigen::Dynamic> jacobian(6, model.nv);
    jacobian.setZero();
    pinocchio::computeFrameJacobian(model, policyData, q, contactFrameId, pinocchio::LOCAL_WORLD_ALIGNED, jacobian);
    const vector_t contactTwistWorld = jacobian * v;
    ContactTwistWorld twist;
    twist.linear = contactTwistWorld.head<3>();
    twist.angular = contactTwistWorld.tail<3>();
    return twist;
  }

  ulh_robot_backend::PlanarVelocity contactTwistInMeasuredWheelLocalFrame(const ContactTwistWorld& contactTwistWorld,
                                                                         const vector_t& measuredState,
                                                                         const std::string& contactFrameName,
                                                                         const std::string& wheelLocalFrameName) {
    ulh_robot_backend::PlanarVelocity velocity;
    const auto& model = interface_.getPinocchioInterface().getModel();
    const pinocchio::FrameIndex contactFrameId = model.getFrameId(contactFrameName);
    const pinocchio::FrameIndex wheelLocalFrameId = model.getFrameId(wheelLocalFrameName);
    validatePinocchioFrame(model, contactFrameName, "MPC contact frame");
    validatePinocchioFrame(model, wheelLocalFrameName, "2WD2WS local command frame");

    pinocchio::Data measuredData(model);
    const vector_t measuredQ = mpcRobotModel_.getGeneralizedCoordinates(measuredState);
    pinocchio::forwardKinematics(model, measuredData, measuredQ);
    pinocchio::updateFramePlacements(model, measuredData);
    const vector3_t contactToWheelLocalWorld =
        measuredData.oMf[wheelLocalFrameId].translation() - measuredData.oMf[contactFrameId].translation();
    const vector3_t linearWheelLocalWorld = contactTwistWorld.linear + contactTwistWorld.angular.cross(contactToWheelLocalWorld);
    const Eigen::Matrix3d worldToWheelLocal = measuredData.oMf[wheelLocalFrameId].rotation().transpose();
    const vector3_t linearLocal = worldToWheelLocal * linearWheelLocalWorld;
    const vector3_t angularLocal = worldToWheelLocal * contactTwistWorld.angular;
    velocity.x = linearLocal.x();
    velocity.y = linearLocal.y();
    velocity.yaw = angularLocal.z();
    return velocity;
  }

  Eigen::Matrix3d measuredWorldToFrameRotation(const vector_t& measuredState, const std::string& frameName) {
    const auto& model = interface_.getPinocchioInterface().getModel();
    const pinocchio::FrameIndex frameId = model.getFrameId(frameName);
    validatePinocchioFrame(model, frameName, "2WD2WS local command frame");

    pinocchio::Data measuredData(model);
    const vector_t measuredQ = mpcRobotModel_.getGeneralizedCoordinates(measuredState);
    pinocchio::forwardKinematics(model, measuredData, measuredQ);
    pinocchio::updateFramePlacements(model, measuredData);
    return measuredData.oMf[frameId].rotation().transpose();
  }

  ulh_robot_backend::PlanarAcceleration contactPlanarAccelerationInMeasuredWheelLocalFrame(
      const PolicySample& policy,
      const vector_t& measuredState,
      const std::string& wheelLocalFrameName,
      size_t contactIndex) {
    vector2_t accelerationWorld = vector2_t::Zero();
    if (const WBMpcSlidingWheelInterface* slidingWheelInterface = getSlidingWheelInterface()) {
      accelerationWorld = slidingWheelInterface->getContactPlanarAcceleration(policy.input, contactIndex);
    }
    const vector3_t accelerationLocal =
        measuredWorldToFrameRotation(measuredState, wheelLocalFrameName) * vector3_t(accelerationWorld.x(), accelerationWorld.y(), 0.0);
    ulh_robot_backend::PlanarAcceleration acceleration;
    acceleration.x = accelerationLocal.x();
    acceleration.y = accelerationLocal.y();
    acceleration.yaw = 0.0;
    return acceleration;
  }

  ulh_robot_backend::PlanarForce contactPlanarForceInMeasuredWheelLocalFrame(const PolicySample& policy,
                                                                             const vector_t& measuredState,
                                                                             const std::string& wheelLocalFrameName,
                                                                             size_t contactIndex) {
    vector6_t wrenchWorld = interface_.getMpcRobotModel().getContactWrench(policy.input, contactIndex);
    if (WBMpcSlidingWheelInterface* slidingWheelInterface = getSlidingWheelInterface()) {
      wrenchWorld = slidingWheelInterface->getReconstructedContactWrench(policy.state, policy.input, contactIndex);
    }
    const vector3_t forceLocal =
        measuredWorldToFrameRotation(measuredState, wheelLocalFrameName) * vector3_t(wrenchWorld.x(), wrenchWorld.y(), 0.0);
    ulh_robot_backend::PlanarForce force;
    force.x = forceLocal.x();
    force.y = forceLocal.y();
    return force;
  }

  ulh_robot_backend::TwoWDTwoWSControllerInput makeWheelInput(
      const ulh_robot_backend::JointStates& jointStates,
      const std::unordered_map<std::string, std::size_t>& stateIndexByName,
      const std::array<std::string, 2>& steeringJoints,
      const std::array<std::string, 2>& driveJoints,
      const ulh_robot_backend::PlanarVelocity& desiredVelocity,
      const ulh_robot_backend::PlanarAcceleration& desiredAcceleration,
      const ulh_robot_backend::PlanarForce& desiredPlanarForce,
      double dt) const {
    ulh_robot_backend::TwoWDTwoWSControllerInput input;
    input.desired_local_velocity = desiredVelocity;
    const bool accelerationIsFinite = isFinite(desiredAcceleration);
    const bool forceIsFinite = isFinite(desiredPlanarForce);
    if (!accelerationIsFinite || !forceIsFinite) {
      RCLCPP_WARN_THROTTLE(
          node_->get_logger(), *node_->get_clock(), 1000,
          "2WD2WS desired local acceleration/force contains non-finite values; "
          "using zero lower feedforward for invalid fields "
          "accel=(%.3f %.3f %.3f) force=(%.3f %.3f)",
          desiredAcceleration.x, desiredAcceleration.y, desiredAcceleration.yaw,
          desiredPlanarForce.x, desiredPlanarForce.y);
    }
    input.desired_local_acceleration = accelerationIsFinite ? desiredAcceleration : ulh_robot_backend::PlanarAcceleration{};
    input.desired_local_planar_force = forceIsFinite ? desiredPlanarForce : ulh_robot_backend::PlanarForce{};
    input.normal_force_per_wheel = nominalNormalForcePerWheel_;
    input.dt = dt;
    input.have_module_state = true;
    for (std::size_t i = 0; i < input.module_state.size(); ++i) {
      input.have_module_state =
          input.have_module_state &&
          readJointValue(stateIndexByName, steeringJoints[i], jointStates.joint_position, input.module_state[i].steering_position) &&
          readJointValue(stateIndexByName, steeringJoints[i], jointStates.joint_velocity, input.module_state[i].steering_velocity) &&
          readJointValue(stateIndexByName, driveJoints[i], jointStates.joint_velocity, input.module_state[i].drive_velocity);
    }
    return input;
  }

  bool readJointValue(const std::unordered_map<std::string, std::size_t>& stateIndexByName,
                      const std::string& jointName,
                      const std::vector<double>& values,
                      double& value) const {
    const auto stateIt = stateIndexByName.find(jointName);
    if (stateIt == stateIndexByName.end() || stateIt->second >= values.size()) {
      return false;
    }
    value = values[stateIt->second];
    return std::isfinite(value);
  }

  void writeWheelOutput(const ulh_robot_backend::TwoWDTwoWSControllerOutput& output,
                        const std::array<std::string, 2>& steeringJoints,
                        const std::array<std::string, 2>& driveJoints,
                        ulh_robot_backend::JointCmd& command,
                        TorqueComponents& components) {
    for (std::size_t i = 0; i < output.module_torque.size(); ++i) {
      writeFeedforwardTorque(steeringJoints[i], output.module_torque[i].steering_command, command, components);
      writeFeedforwardTorque(driveJoints[i], output.module_torque[i].drive_command, command, components);
    }
  }

  void writeFeedforwardTorque(const std::string& jointName,
                              double torque,
                              ulh_robot_backend::JointCmd& command,
                              TorqueComponents& components) {
    const auto backendIt = backendJointIndexByName_.find(jointName);
    if (backendIt == backendJointIndexByName_.end()) {
      return;
    }
    const std::size_t index = backendIt->second;
    command.joint_torque[index] += torque;
    components.feedforward[index] += torque;
  }

  void publishCommand(const TorqueComponents& components, double time) {
    if (!pdConfig_.monitor.enabled) {
      return;
    }
    const rclcpp::Time stamp(static_cast<int64_t>(std::llround(time * 1.0e9)), RCL_ROS_TIME);
    publishJointTorqueMessage(torqueTotalPublisher_, components.jointNames, components.total, stamp);
    publishJointTorqueMessage(torquePdPublisher_, components.jointNames, components.pd, stamp);
    publishJointTorqueMessage(torqueFeedforwardPublisher_, components.jointNames, components.feedforward, stamp);
    publishTorqueMargin(components, stamp);
  }

  void publishJointTorqueMessage(const rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr& publisher,
                                 const std::vector<std::string>& names,
                                 const std::vector<double>& efforts,
                                 const rclcpp::Time& stamp) const {
    if (!publisher) {
      return;
    }
    sensor_msgs::msg::JointState message;
    message.header.stamp = stamp;
    message.name = names;
    message.effort = efforts;
    publisher->publish(std::move(message));
  }

  void publishTorqueMargin(const TorqueComponents& components, const rclcpp::Time& stamp) const {
    if (!torqueMarginPublisher_) {
      return;
    }
    diagnostic_msgs::msg::DiagnosticArray message;
    message.header.stamp = stamp;
    message.status.reserve(components.jointNames.size());
    for (std::size_t i = 0; i < components.jointNames.size(); ++i) {
      const std::string& jointName = components.jointNames[i];
      const auto gainIt = pdConfig_.gainsByJoint.find(jointName);
      const double limit = gainIt != pdConfig_.gainsByJoint.end() ? gainIt->second.effortLimit : std::numeric_limits<double>::infinity();
      const double ratio = std::isfinite(limit) ? std::abs(components.total[i]) / limit : 0.0;
      const double margin = std::isfinite(limit) ? limit - std::abs(components.total[i]) : std::numeric_limits<double>::infinity();

      diagnostic_msgs::msg::DiagnosticStatus status;
      status.name = jointName;
      if (ratio >= pdConfig_.monitor.criticalRatio) {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
        status.message = "SAT";
      } else if (ratio >= pdConfig_.monitor.warningRatio) {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        status.message = "WARN";
      } else {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
        status.message = "OK";
      }
      appendKeyValue(status, "total", components.total[i]);
      appendKeyValue(status, "limit", limit);
      appendKeyValue(status, "ratio", ratio);
      appendKeyValue(status, "margin", margin);
      appendKeyValue(status, "state", status.message);
      message.status.push_back(std::move(status));
    }
    torqueMarginPublisher_->publish(std::move(message));
  }

  void appendKeyValue(diagnostic_msgs::msg::DiagnosticStatus& status, const std::string& key, double value) const {
    diagnostic_msgs::msg::KeyValue keyValue;
    keyValue.key = key;
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(6) << value;
    keyValue.value = stream.str();
    status.values.push_back(std::move(keyValue));
  }

  void appendKeyValue(diagnostic_msgs::msg::DiagnosticStatus& status, const std::string& key, const std::string& value) const {
    diagnostic_msgs::msg::KeyValue keyValue;
    keyValue.key = key;
    keyValue.value = value;
    status.values.push_back(std::move(keyValue));
  }

  TargetTrajectories currentObservationToResetTrajectory(const SystemObservation& observation) const {
    vector_t targetState = observation.state;
    targetState.tail(mpcRobotModel_.getGenCoordinatesDim()) = vector_t::Zero(mpcRobotModel_.getGenCoordinatesDim());
    targetState.segment<2>(4) = vector_t::Zero(2);
    const vector_t targetInput = weightCompensatingInput(interface_.getPinocchioInterface(), {true, true}, mpcRobotModel_);
    return TargetTrajectories({observation.time}, {targetState}, {targetInput});
  }

  void recordWorkerException() {
    std::lock_guard<std::mutex> lock(workerExceptionMutex_);
    if (workerException_ == nullptr) {
      workerException_ = std::current_exception();
    }
    stopRequested_.store(true);
  }

  const std::array<std::string, 2> leftSteeringJoints_{"left_F_turn_joint", "left_R_turn_joint"};
  const std::array<std::string, 2> leftDriveJoints_{"left_F_wheel_joint", "left_R_wheel_joint"};
  const std::array<std::string, 2> rightSteeringJoints_{"right_F_turn_joint", "right_R_turn_joint"};
  const std::array<std::string, 2> rightDriveJoints_{"right_F_wheel_joint", "right_R_wheel_joint"};

  WBMpcSlidingWheelInterface* getSlidingWheelInterface() {
    return dynamic_cast<WBMpcSlidingWheelInterface*>(&interface_);
  }

  const WBMpcSlidingWheelInterface* getSlidingWheelInterface() const {
    return dynamic_cast<const WBMpcSlidingWheelInterface*>(&interface_);
  }

  rclcpp::Node::SharedPtr node_;
  Config config_;
  WBMpcSlidingContactInterface& interface_;
  MPC_MRT_Interface mpcMrtInterface_;
  WBAccelMpcRobotModel<scalar_t>& mpcRobotModel_;
  std::shared_ptr<FullIkBufferedReference> fullIkReferencePtr_;
  std::shared_ptr<std::atomic<double>> mpcObservationTime_;
  IntegratedPdConfig pdConfig_;
  LoadedUlhQpConfig qpConfig_;
  ulh_robot_backend::TwoWDTwoWSControllerCore leftWheelController_;
  ulh_robot_backend::TwoWDTwoWSControllerCore rightWheelController_;
  PlanarVelocityCommandFilterState leftWheelCommandFilter_;
  PlanarVelocityCommandFilterState rightWheelCommandFilter_;
  double nominalNormalForcePerWheel_ = 0.0;
  std::unique_ptr<ulh_robot_backend::RobotBackEndInterface> backend_;
  std::unique_ptr<ulh_robot_backend::VisualizerThread> visualizer_;
  std::unique_ptr<HumanoidVisualizer> mpcTrajectoryVisualizer_;

  std::vector<std::string> backendJointNames_;
  std::unordered_map<std::string, std::size_t> backendJointIndexByName_;
  SystemObservation currentObservation_;

  std::atomic<bool> stopRequested_{false};
  std::atomic<bool> initialObservationReady_{false};
  mutable double lastWheelCommandDiagnosticTime_ = -1.0e9;
  std::jthread solverWorker_;
  std::jthread controlWorker_;
  mutable std::mutex workerExceptionMutex_;
  std::exception_ptr workerException_;
  mutable double lastMpcJointCommandDiagnosticTime_ = -1.0e9;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr torqueTotalPublisher_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr torquePdPublisher_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr torqueFeedforwardPublisher_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr torqueMarginPublisher_;
};

// ============================================================================
// Main Wiring
// ============================================================================

int main(int argc, char** argv) {
  const std::vector<std::string> programArgs = rclcpp::remove_ros_arguments(argc, argv);
  if (programArgs.size() < 6) {
    throw std::runtime_error("No robot name, config file, target command file, description file, or gait file specified. Aborting.");
  }

  const std::string robotName(programArgs[1]);
  const std::string taskFile(programArgs[2]);
  const std::string referenceFile(programArgs[3]);
  const std::string urdfFile(programArgs[4]);
  const std::string gaitFile(programArgs[5]);
  (void)gaitFile;

  rclcpp::init(argc, argv);
  rclcpp::Node::SharedPtr nodeHandle = std::make_shared<rclcpp::Node>(robotName + "_wb_mpc_full_ik_sliding_sqp");

  const MpcInputMode mpcInputMode = parseMpcInputMode(declareAndGet<std::string>(*nodeHandle, "mpc_input_mode", "sliding_wheel"));
  std::unique_ptr<WBMpcSlidingContactInterface> interfacePtr =
      makeSlidingContactInterface(taskFile, urdfFile, referenceFile, mpcInputMode);
  RCLCPP_INFO(nodeHandle->get_logger(), "Full-IK sliding MPC input mode: %s", toString(mpcInputMode));
  WBMpcSlidingContactInterface& interface = *interfacePtr;

  full_ik_solver::FullIkConfigLoader fullIkConfigLoader(*nodeHandle);
  full_ik_solver::FullIkConfig fullIkConfig = fullIkConfigLoader.load();
  alignFullIkConfigWithMpcInitialState(fullIkConfig, interface.getInitialState(), interface.modelSettings().mpcModelJointNames);
  const bool enableUlhMujoco = declareAndGet<bool>(*nodeHandle, "ulh_mujoco.enabled", false);
  const std::string defaultReferenceTimeSource = enableUlhMujoco ? "mujoco_observation" : "ros_clock";
  std::shared_ptr<std::atomic<double>> mpcObservationTime =
      std::make_shared<std::atomic<double>>(std::numeric_limits<double>::quiet_NaN());

  const FullIkBufferedReferenceConfig bufferedReferenceConfig =
      FullIkBufferedReferenceConfig::load(taskFile, "ik_reference", interface.modelSettings().verboseCppAd);
  const BufferedIkWbMpcReferenceManagerConfig referenceManagerConfig =
      BufferedIkWbMpcReferenceManagerConfig::loadConfig(taskFile, "ik_reference", interface.modelSettings().verboseCppAd);

  std::shared_ptr<FullIkBufferedReference> fullIkReference =
      std::make_shared<FullIkBufferedReference>(bufferedReferenceConfig, fullIkConfig, interface.modelSettings().mpcModelJointNames);
  fullIkReference->start();

  FullIkMpcRosInputBridge inputBridge(*nodeHandle, fullIkConfig, bufferedReferenceConfig, interface.getInitialState(),
                                      interface.modelSettings().mpcModelJointNames, fullIkReference, defaultReferenceTimeSource,
                                      mpcObservationTime);

  std::shared_ptr<SwingTrajectoryPlanner> swingTrajectoryPlanner =
      std::make_shared<SwingTrajectoryPlanner>(loadSwingTrajectorySettings(taskFile, "swing_trajectory_config", false), N_CONTACTS);
  std::shared_ptr<BufferedIkWbMpcReferenceManager> referenceManager = std::make_shared<BufferedIkWbMpcReferenceManager>(
      GaitSchedule::loadGaitSchedule(referenceFile, interface.modelSettings(), false), std::move(swingTrajectoryPlanner),
      interface.getPinocchioInterface(), interface.getMpcRobotModel(), fullIkReference, referenceManagerConfig);
  referenceManager->setArmSwingReferenceActive(false);

  interface.setSwitchedModelReferenceManager(referenceManager);
  interface.setupOptimalControlProblem();

  SqpMpc mpc(interface.mpcSettings(), interface.sqpSettings(), interface.getOptimalControlProblem(), interface.getInitializer());
  mpc.getSolverPtr()->setReferenceManager(referenceManager);

  auto qos = rclcpp::QoS(1);
  qos.best_effort();

  RCLCPP_INFO(nodeHandle->get_logger(),
              "Full IK sliding SQP MPC ready: pico_reset=%.1fHz ik=%.1fHz buffer_sample=%.1fHz mpc_sample=%.1fHz horizon=%.3f",
              bufferedReferenceConfig.picoInputHz, bufferedReferenceConfig.ikSolverHz, bufferedReferenceConfig.bufferSampleHz,
              referenceManagerConfig.mpcSampleHz, interface.mpcSettings().timeHorizon_);

  if (enableUlhMujoco) {
    UlhIntegratedMpcMujocoLoop::Config ulhConfig;
    ulhConfig.taskFile = taskFile;
    ulhConfig.modelPath = declareAndGet<std::string>(
        *nodeHandle, "ulh_mujoco.model_path", packageShareFile("wheel_g1_description", {"mujoco", "wheel_g1.xml"}));
    ulhConfig.pdConfigPath = declareAndGet<std::string>(
        *nodeHandle, "ulh_mujoco.pd_config_path", packageShareFile("ulh_robot_backend", {"config", "g1_mpc_mujoco_pd.yaml"}));
    ulhConfig.monitorConfigPath = declareAndGet<std::string>(
        *nodeHandle, "ulh_mujoco.monitor_config_path", packageShareFile("ulh_robot_backend", {"config", "monitor.yaml"}));
    ulhConfig.qpConfigPath = declareAndGet<std::string>(
        *nodeHandle, "ulh_mujoco.qp_config_path", packageShareFile("ulh_robot_backend", {"config", "controller.yaml"}));
    ulhConfig.modelInfoPath = declareAndGet<std::string>(
        *nodeHandle, "ulh_mujoco.model_info_path", packageShareFile("ulh_robot_backend", {"config", "wheel_g1_model_info.yaml"}));
    ulhConfig.wheelCommandFilter = loadWheelCommandFilterConfig(ulhConfig.qpConfigPath, ulhConfig.wheelCommandFilter);
    ulhConfig.wheelCommandZeroGate = loadWheelCommandZeroGateConfig(ulhConfig.qpConfigPath, ulhConfig.wheelCommandZeroGate);
    ulhConfig.contactVelocityServo = loadContactVelocityServoConfig(ulhConfig.qpConfigPath, ulhConfig.contactVelocityServo);
    ulhConfig.physicsRateHz = declareAndGet<double>(*nodeHandle, "ulh_mujoco.physics_rate_hz", ulhConfig.physicsRateHz);
    ulhConfig.controlRateHz = declareAndGet<double>(*nodeHandle, "ulh_mujoco.control_rate_hz", ulhConfig.controlRateHz);
    ulhConfig.mpcRateHz = declareAndGet<double>(*nodeHandle, "ulh_mujoco.mpc_rate_hz", ulhConfig.mpcRateHz);
    ulhConfig.visualizerRateHz = declareAndGet<double>(*nodeHandle, "ulh_mujoco.visualizer_rate_hz", ulhConfig.visualizerRateHz);
    ulhConfig.enableMpcTrajectoryVisualization = declareAndGet<bool>(
        *nodeHandle, "ulh_mujoco.mpc_trajectory_visualization.enabled", ulhConfig.enableMpcTrajectoryVisualization);
    ulhConfig.mpcTrajectoryVisualizerRateHz = declareAndGet<double>(
        *nodeHandle, "ulh_mujoco.mpc_trajectory_visualization.rate_hz", ulhConfig.mpcTrajectoryVisualizerRateHz);
    ulhConfig.runtimeRateScale = declareAndGet<double>(*nodeHandle, "ulh_mujoco.runtime_rate_scale", ulhConfig.runtimeRateScale);
    ulhConfig.policyLookahead = declareAndGet<double>(*nodeHandle, "ulh_mujoco.policy_lookahead_s", ulhConfig.policyLookahead);
    ulhConfig.enableMpcCommand = declareAndGet<bool>(*nodeHandle, "ulh_mujoco.enable_mpc_command", ulhConfig.enableMpcCommand);
    ulhConfig.enableFeedforwardCommand =
        declareAndGet<bool>(*nodeHandle, "ulh_mujoco.enable_feedforward", ulhConfig.enableFeedforwardCommand);
    ulhConfig.initializeQposFromPdDefaults =
        declareAndGet<bool>(*nodeHandle, "ulh_mujoco.initialize_qpos_from_pd_defaults", ulhConfig.initializeQposFromPdDefaults);
    ulhConfig.wheelCommandFilter.enabled = declareAndGet<bool>(
        *nodeHandle, "ulh_mujoco.wheel_cmd_filter.enabled", ulhConfig.wheelCommandFilter.enabled);
    ulhConfig.wheelCommandFilter.cutoffHz = declareAndGet<double>(
        *nodeHandle, "ulh_mujoco.wheel_cmd_filter.cutoff_hz", ulhConfig.wheelCommandFilter.cutoffHz);
    ulhConfig.wheelCommandFilter.maxLinearAcceleration = declareAndGet<double>(
        *nodeHandle, "ulh_mujoco.wheel_cmd_filter.max_linear_accel", ulhConfig.wheelCommandFilter.maxLinearAcceleration);
    ulhConfig.wheelCommandFilter.maxYawAcceleration = declareAndGet<double>(
        *nodeHandle, "ulh_mujoco.wheel_cmd_filter.max_yaw_accel", ulhConfig.wheelCommandFilter.maxYawAcceleration);
    ulhConfig.wheelCommandZeroGate.enabled = declareAndGet<bool>(
        *nodeHandle, "ulh_mujoco.wheel_cmd_zero_gate.enabled", ulhConfig.wheelCommandZeroGate.enabled);
    ulhConfig.wheelCommandZeroGate.commandNormThreshold = declareAndGet<double>(
        *nodeHandle, "ulh_mujoco.wheel_cmd_zero_gate.command_norm_threshold", ulhConfig.wheelCommandZeroGate.commandNormThreshold);
    ulhConfig.contactVelocityServo.enabled = declareAndGet<bool>(
        *nodeHandle, "ulh_mujoco.contact_velocity_servo.enabled", ulhConfig.contactVelocityServo.enabled);
    ulhConfig.contactVelocityServo.xyKp = declareAndGet<double>(
        *nodeHandle, "ulh_mujoco.contact_velocity_servo.xy_kp", ulhConfig.contactVelocityServo.xyKp);
    ulhConfig.contactVelocityServo.yawKp = declareAndGet<double>(
        *nodeHandle, "ulh_mujoco.contact_velocity_servo.yaw_kp", ulhConfig.contactVelocityServo.yawKp);
    ulhConfig.contactVelocityServo.maxXySpeed = declareAndGet<double>(
        *nodeHandle, "ulh_mujoco.contact_velocity_servo.max_xy_speed", ulhConfig.contactVelocityServo.maxXySpeed);
    ulhConfig.contactVelocityServo.maxYawRate = declareAndGet<double>(
        *nodeHandle, "ulh_mujoco.contact_velocity_servo.max_yaw_rate", ulhConfig.contactVelocityServo.maxYawRate);
    ulhConfig.contactVelocityServo.deadbandXy = declareAndGet<double>(
        *nodeHandle, "ulh_mujoco.contact_velocity_servo.deadband_xy", ulhConfig.contactVelocityServo.deadbandXy);
    ulhConfig.contactVelocityServo.deadbandYaw = declareAndGet<double>(
        *nodeHandle, "ulh_mujoco.contact_velocity_servo.deadband_yaw", ulhConfig.contactVelocityServo.deadbandYaw);
    ulhConfig.jointStatesTopic = declareAndGet<std::string>(*nodeHandle, "ulh_mujoco.joint_states_topic", ulhConfig.jointStatesTopic);
    ulhConfig.worldFrame = declareAndGet<std::string>(*nodeHandle, "ulh_mujoco.world_frame", ulhConfig.worldFrame);
    ulhConfig.baseFrame = declareAndGet<std::string>(*nodeHandle, "ulh_mujoco.base_frame", ulhConfig.baseFrame);
    ulhConfig.leftContactFrame = declareAndGet<std::string>(*nodeHandle, "ulh_mujoco.left_contact_frame", ulhConfig.leftContactFrame);
    ulhConfig.rightContactFrame = declareAndGet<std::string>(*nodeHandle, "ulh_mujoco.right_contact_frame", ulhConfig.rightContactFrame);
    ulhConfig.leftWheelLocalFrame =
        declareAndGet<std::string>(*nodeHandle, "ulh_mujoco.left_wheel_local_frame", ulhConfig.leftWheelLocalFrame);
    ulhConfig.rightWheelLocalFrame =
        declareAndGet<std::string>(*nodeHandle, "ulh_mujoco.right_wheel_local_frame", ulhConfig.rightWheelLocalFrame);

    UlhIntegratedMpcMujocoLoop integratedLoop(nodeHandle, std::move(ulhConfig), interface, mpc, fullIkReference, mpcObservationTime);
    integratedLoop.run();

    std::thread rosSpinThread([&nodeHandle]() { rclcpp::spin(nodeHandle); });
    std::exception_ptr runtimeException;
    try {
      while (rclcpp::ok()) {
        integratedLoop.rethrowWorkerException();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
    } catch (...) {
      runtimeException = std::current_exception();
      rclcpp::shutdown();
    }
    integratedLoop.stop();
    if (rosSpinThread.joinable()) {
      rosSpinThread.join();
    }
    fullIkReference->stop();
    if (runtimeException != nullptr) {
      std::rethrow_exception(runtimeException);
    }
    return 0;
  }

  MPC_ROS_Interface mpcNode(mpc, robotName);
  mpcNode.launchNodes(nodeHandle, qos);

  fullIkReference->stop();
  return 0;
}
