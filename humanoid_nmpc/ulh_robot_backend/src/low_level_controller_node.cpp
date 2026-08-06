#include <ament_index_cpp/get_package_share_directory.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "2wd_2ws_controller/2WD2WSController.h"
#include "ulh_robot_backend/G1PDController.hpp"

namespace
{

using JointState = sensor_msgs::msg::JointState;
using ulh_robot_backend::G1PDController;
using ulh_robot_backend::G1PDJointConfig;
using ulh_robot_backend::PDJointConfig;
using ulh_robot_backend::PlanarVelocity;
using ulh_robot_backend::QPSolverConfig;
using ulh_robot_backend::TwoWDTwoWSControllerCore;
using ulh_robot_backend::TwoWDTwoWSControllerConfig;
using ulh_robot_backend::TwoWDTwoWSControllerInput;
using ulh_robot_backend::TwoWDTwoWSControllerOutput;
using ulh_robot_backend::TwoWDTwoWSModuleState;

struct LoadedPdConfig
{
  std::vector<G1PDJointConfig> joint_configs;
  std::vector<std::string> joint_names;
};

struct LoadedQpConfig
{
  TwoWDTwoWSControllerConfig controller_config;
  double command_timeout{};
  double gravity{};
  double wheel_foot_mass{};
};

double readRequiredDouble(const YAML::Node & node, const std::string & key)
{
  if (!node[key]) {
    throw std::runtime_error("Missing required config key: " + key);
  }
  return node[key].as<double>();
}

double readOptionalDouble(const YAML::Node & node, const std::string & key, const double fallback)
{
  return node && node[key] ? node[key].as<double>() : fallback;
}

std::string readRequiredString(const YAML::Node & node, const std::string & key)
{
  if (!node[key]) {
    throw std::runtime_error("Missing required config key: " + key);
  }
  return node[key].as<std::string>();
}

void appendJointGroup(
  const YAML::Node & controller_node,
  const std::string & group_key,
  const double effort_limit,
  LoadedPdConfig & loaded_config)
{
  const auto group = controller_node[group_key];
  if (!group || !group.IsSequence()) {
    throw std::runtime_error("PD config key must be a sequence: " + group_key);
  }

  for (const auto & joint : group) {
    G1PDJointConfig config;
    config.joint_name = readRequiredString(joint, "joint_name");
    config.kp = readRequiredDouble(joint, "kp");
    config.kd = readRequiredDouble(joint, "kd");
    config.default_angle = readRequiredDouble(joint, "default");
    config.effort_limit = readOptionalDouble(joint, "effort_limit", effort_limit);

    loaded_config.joint_names.push_back(config.joint_name);
    loaded_config.joint_configs.push_back(std::move(config));
  }
}

LoadedPdConfig loadPdConfig(const std::string & config_path)
{
  const auto root = YAML::LoadFile(config_path);
  const auto controller_node = root["low_level_controller"];
  if (!controller_node) {
    throw std::runtime_error("PD config must contain low_level_controller root");
  }

  const auto effort_limits = controller_node["effort_limits"];
  if (!effort_limits) {
    throw std::runtime_error("PD config must contain effort_limits");
  }

  LoadedPdConfig loaded_config;
  appendJointGroup(
    controller_node, "upper_joints", readRequiredDouble(effort_limits, "upper"), loaded_config);

  return loaded_config;
}

void loadModelInfo(const std::string & model_info_path, LoadedQpConfig & loaded_config)
{
  const auto root = YAML::LoadFile(model_info_path);
  const auto params = root["/**"] ? root["/**"]["ros__parameters"] : YAML::Node();
  if (!params) {
    throw std::runtime_error("Model info config must contain /**/ros__parameters root");
  }

  auto & qp = loaded_config.controller_config.qp;
  loaded_config.gravity = readRequiredDouble(params, "gravity");
  loaded_config.command_timeout = readRequiredDouble(params, "command_timeout");
  loaded_config.wheel_foot_mass = readRequiredDouble(params, "wheel_foot_mass");
  qp.wheel_radius = readOptionalDouble(params, "wheel_radius", qp.wheel_radius);
  qp.front_wheel_x = readOptionalDouble(params, "front_wheel_x", qp.front_wheel_x);
  qp.rear_wheel_x = readOptionalDouble(params, "rear_wheel_x", qp.rear_wheel_x);
  qp.max_drive_velocity = readOptionalDouble(params, "max_drive_velocity", qp.max_drive_velocity);
  qp.max_drive_torque = readOptionalDouble(params, "max_drive_torque", qp.max_drive_torque);
  qp.max_steering_velocity =
    readOptionalDouble(params, "max_steering_velocity", qp.max_steering_velocity);
  qp.max_steering_torque =
    readOptionalDouble(params, "max_steering_torque", qp.max_steering_torque);
  qp.steering_inertia_z =
    readOptionalDouble(params, "steering_inertia_z", qp.steering_inertia_z);
  qp.drive_inertia_z = readOptionalDouble(params, "drive_inertia_z", qp.drive_inertia_z);
  qp.drive_inertia_y = readOptionalDouble(params, "drive_inertia_y", qp.drive_inertia_y);
  qp.contact_patch_radius =
    readOptionalDouble(params, "contact_patch_radius", qp.contact_patch_radius);
  qp.friction_mu = readOptionalDouble(params, "friction_mu", qp.friction_mu);
}

LoadedQpConfig loadQpConfig(
  const std::string & controller_path,
  const std::string & model_info_path)
{
  LoadedQpConfig loaded_config;
  loadModelInfo(model_info_path, loaded_config);

  const auto root = YAML::LoadFile(controller_path);
  const auto controller_node = root["2WD2WSQPController"] ?
    root["2WD2WSQPController"] :
    root["velocity_controller"]["ros__parameters"];
  if (!controller_node) {
    throw std::runtime_error(
      "QP config must contain 2WD2WSQPController or velocity_controller/ros__parameters root");
  }

  auto & qp = loaded_config.controller_config.qp;
  qp.minimum_steering_speed =
    readOptionalDouble(controller_node, "minimum_steering_speed", qp.minimum_steering_speed);
  qp.max_drive_acceleration =
    readOptionalDouble(controller_node, "max_drive_acceleration", qp.max_drive_acceleration);
  qp.qp_dt = readOptionalDouble(controller_node, "qp_dt", readOptionalDouble(controller_node, "qp", qp.qp_dt));
  qp.friction_velocity_deadband =
    readOptionalDouble(controller_node, "friction_velocity_deadband", qp.friction_velocity_deadband);
  qp.qp_steering_angle_weight =
    readOptionalDouble(controller_node, "qp_steering_angle_weight", qp.qp_steering_angle_weight);
  qp.qp_drive_velocity_weight =
    readOptionalDouble(controller_node, "qp_drive_velocity_weight", qp.qp_drive_velocity_weight);
  qp.qp_steering_torque_weight =
    readOptionalDouble(controller_node, "qp_steering_torque_weight", qp.qp_steering_torque_weight);
  qp.qp_drive_torque_weight =
    readOptionalDouble(controller_node, "qp_drive_torque_weight", qp.qp_drive_torque_weight);
  qp.steering_reverse_hysteresis_rad =
    readOptionalDouble(controller_node, "steering_reverse_hysteresis_rad", qp.steering_reverse_hysteresis_rad);
  auto & pd = loaded_config.controller_config.pd;
  pd.steering = PDJointConfig{
    "lower_steering", readOptionalDouble(controller_node, "steering_feedback_kp", 0.0),
    readOptionalDouble(controller_node, "steering_feedback_kd", 0.0), 0.0,
    qp.max_steering_torque};
  pd.drive = PDJointConfig{
    "lower_drive", readOptionalDouble(controller_node, "drive_feedback_kp", 0.0), 0.0, 0.0,
    qp.max_drive_torque};

  return loaded_config;
}

std::string defaultConfigPath(const std::string & filename)
{
  return (
    std::filesystem::path(
      ament_index_cpp::get_package_share_directory("ulh_robot_backend")) /
    "config" / filename).string();
}

void addTorque(
  const std::string & joint_name,
  const double torque,
  std::vector<std::string> & ordered_names,
  std::unordered_map<std::string, double> & torques)
{
  const auto inserted = torques.emplace(joint_name, torque);
  if (inserted.second) {
    ordered_names.push_back(joint_name);
  } else {
    inserted.first->second += torque;
  }
}

bool readStateValue(
  const std::unordered_map<std::string, std::size_t> & index_by_name,
  const std::string & joint_name,
  const std::vector<double> & values,
  double & value)
{
  const auto state = index_by_name.find(joint_name);
  if (state == index_by_name.end() || state->second >= values.size()) {
    return false;
  }
  value = values[state->second];
  return std::isfinite(value);
}

}  // namespace

class LowLevelControllerNode : public rclcpp::Node
{
public:
  LowLevelControllerNode()
  : Node("low_level_controller_node")
  {
    const auto pd_config_path =
      declare_parameter<std::string>("pd_config_path", defaultConfigPath("pd_param.yaml"));
    const auto qp_config_path =
      declare_parameter<std::string>("qp_config_path", defaultConfigPath("controller.yaml"));
    const auto model_info_path =
      declare_parameter<std::string>("model_info_path", defaultConfigPath("wheel_g1_model_info.yaml"));

    const auto loaded_pd_config = loadPdConfig(pd_config_path);
    const auto loaded_qp_config = loadQpConfig(qp_config_path, model_info_path);

    upper_joint_configs_ = loaded_pd_config.joint_configs;
    upper_joint_names_ = loaded_pd_config.joint_names;
    capture_initial_pose_as_default_ =
      declare_parameter<bool>("capture_initial_pose_as_default", true);
    startup_hold_s_ = declare_parameter<double>("startup_hold_s", 0.25);
    if (startup_hold_s_ < 0.0) {
      throw std::runtime_error("startup_hold_s must be non-negative");
    }
    upper_pd_controller_ = std::make_unique<G1PDController>(upper_joint_configs_);
    left_controller_ =
      std::make_unique<TwoWDTwoWSControllerCore>(loaded_qp_config.controller_config);
    right_controller_ =
      std::make_unique<TwoWDTwoWSControllerCore>(loaded_qp_config.controller_config);
    command_timeout_ = rclcpp::Duration::from_seconds(loaded_qp_config.command_timeout);
    nominal_normal_force_per_wheel_ =
      0.5 * loaded_qp_config.wheel_foot_mass * loaded_qp_config.gravity;

    torque_pub_ = create_publisher<JointState>(
      declare_parameter<std::string>("joint_torque_topic", "joint_cmd_torque"), 10);

    joint_state_sub_ = create_subscription<JointState>(
      declare_parameter<std::string>("joint_states_topic", "joint_states"), 10,
      [this](JointState::SharedPtr msg) { handleJointState(*msg); });

    cmd_vel_stamped_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      declare_parameter<std::string>("cmd_vel_topic", "cmd_vel"), 10,
      [this](geometry_msgs::msg::TwistStamped::SharedPtr msg) {
        setCommand(msg->twist, messageStampOrNow(msg->header.stamp));
      });

    const auto cmd_vel_unstamped_topic =
      declare_parameter<std::string>("cmd_vel_unstamped_topic", "");
    if (!cmd_vel_unstamped_topic.empty()) {
      cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        cmd_vel_unstamped_topic, 10,
        [this](geometry_msgs::msg::Twist::SharedPtr msg) {
          setCommand(*msg);
        });
    }

    RCLCPP_INFO(
      get_logger(),
      "Loaded %zu upper PD configs from %s and 2WD-2WS QP config from %s",
      upper_joint_names_.size(), pd_config_path.c_str(), qp_config_path.c_str());
  }

private:
  rclcpp::Time messageStampOrNow(const builtin_interfaces::msg::Time & stamp) const
  {
    if (stamp.sec == 0 && stamp.nanosec == 0) {
      return now();
    }
    return rclcpp::Time(stamp, get_clock()->get_clock_type());
  }

  void setCommand(const geometry_msgs::msg::Twist & twist)
  {
    setCommand(twist, now());
  }

  void setCommand(const geometry_msgs::msg::Twist & twist, const rclcpp::Time & stamp)
  {
    latest_command_.x = twist.linear.x;
    latest_command_.y = twist.linear.y;
    latest_command_.yaw = twist.angular.z;
    last_command_time_ = stamp;
    have_command_ = true;
  }

  PlanarVelocity activeCommand(const rclcpp::Time & stamp) const
  {
    if (!have_command_ || stamp - last_command_time_ > command_timeout_) {
      return {};
    }
    return latest_command_;
  }

  double activeNormalForcePerWheel() const
  {
    return nominal_normal_force_per_wheel_;
  }

  bool fillModuleState(
    const JointState & msg,
    const std::unordered_map<std::string, std::size_t> & index_by_name,
    const std::array<std::string, 2> & steering_joints,
    const std::array<std::string, 2> & drive_joints,
    std::array<TwoWDTwoWSModuleState, 2> & module_state) const
  {
    for (std::size_t i = 0; i < module_state.size(); ++i) {
      if (!readStateValue(
          index_by_name, steering_joints[i], msg.position,
          module_state[i].steering_position) ||
        !readStateValue(
          index_by_name, steering_joints[i], msg.velocity,
          module_state[i].steering_velocity) ||
        !readStateValue(index_by_name, drive_joints[i], msg.velocity, module_state[i].drive_velocity))
      {
        return false;
      }
    }
    return true;
  }

  TwoWDTwoWSControllerInput makeControllerInput(
    const JointState & msg,
    const std::unordered_map<std::string, std::size_t> & index_by_name,
    const std::array<std::string, 2> & steering_joints,
    const std::array<std::string, 2> & drive_joints,
    const double dt,
    const rclcpp::Time & stamp) const
  {
    TwoWDTwoWSControllerInput input;
    input.desired_local_velocity = activeCommand(stamp);
    input.have_module_state =
      fillModuleState(msg, index_by_name, steering_joints, drive_joints, input.module_state);
    input.normal_force_per_wheel = activeNormalForcePerWheel();
    input.dt = dt;
    return input;
  }

  void appendLowerTorques(
    const TwoWDTwoWSControllerOutput & output,
    const std::array<std::string, 2> & steering_joints,
    const std::array<std::string, 2> & drive_joints,
    std::vector<std::string> & ordered_names,
    std::unordered_map<std::string, double> & torques) const
  {
    for (std::size_t i = 0; i < output.module_torque.size(); ++i) {
      addTorque(steering_joints[i], output.module_torque[i].steering_command, ordered_names, torques);
      addTorque(drive_joints[i], output.module_torque[i].drive_command, ordered_names, torques);
    }
  }

  void maybeCaptureInitialDefaultPose(
    const JointState & msg,
    const std::unordered_map<std::string, std::size_t> & index_by_name)
  {
    if (!capture_initial_pose_as_default_ || captured_initial_default_pose_) {
      return;
    }

    auto captured_configs = upper_joint_configs_;
    for (auto & config : captured_configs) {
      double position = 0.0;
      if (!readStateValue(index_by_name, config.joint_name, msg.position, position)) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Waiting to capture default pose; missing position for '%s'",
          config.joint_name.c_str());
        return;
      }
      config.default_angle = position;
    }

    upper_joint_configs_ = std::move(captured_configs);
    upper_pd_controller_ = std::make_unique<G1PDController>(upper_joint_configs_);
    captured_initial_default_pose_ = true;
    RCLCPP_INFO(get_logger(), "Captured first measured upper joint state as PD default pose");
  }

  void handleJointState(const JointState & msg)
  {
    std::unordered_map<std::string, std::size_t> state_index_by_name;
    state_index_by_name.reserve(msg.name.size());
    for (std::size_t i = 0; i < msg.name.size(); ++i) {
      state_index_by_name.emplace(msg.name[i], i);
    }
    maybeCaptureInitialDefaultPose(msg, state_index_by_name);

    const auto stamp = messageStampOrNow(msg.header.stamp);
    if (first_joint_state_time_.nanoseconds() == 0) {
      first_joint_state_time_ = stamp;
    }
    if (!controller_started_) {
      const bool default_pose_ready =
        !capture_initial_pose_as_default_ || captured_initial_default_pose_;
      const bool startup_hold_elapsed =
        (stamp - first_joint_state_time_).seconds() >= startup_hold_s_;
      if (!default_pose_ready || !startup_hold_elapsed) {
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "Waiting to start torque control: default_pose=%s startup_hold=%.3f/%.3f s",
          default_pose_ready ? "ready" : "waiting",
          std::max(0.0, (stamp - first_joint_state_time_).seconds()),
          startup_hold_s_);
        return;
      }

      left_controller_->reset();
      right_controller_->reset();
      last_joint_state_time_ = stamp;
      controller_started_ = true;
      RCLCPP_INFO(get_logger(), "Starting torque control after deterministic startup hold");
    }

    const double dt = last_joint_state_time_.nanoseconds() == 0 ?
      0.002 :
      std::clamp((stamp - last_joint_state_time_).seconds(), 1.0e-4, 0.05);
    last_joint_state_time_ = stamp;

    std::vector<std::string> ordered_names;
    std::unordered_map<std::string, double> torques;
    ordered_names.reserve(upper_joint_names_.size() + 8);
    torques.reserve(upper_joint_names_.size() + 8);

    for (const auto & joint_name : upper_joint_names_) {
      const auto state = state_index_by_name.find(joint_name);
      if (state == state_index_by_name.end()) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Joint state is missing configured joint '%s'", joint_name.c_str());
        continue;
      }

      const auto index = state->second;
      if (index >= msg.position.size()) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Joint state position array is too small for '%s'", joint_name.c_str());
        continue;
      }

      const double current_position = msg.position[index];
      const double current_velocity = index < msg.velocity.size() ? msg.velocity[index] : 0.0;
      const double torque =
        upper_pd_controller_->computeFromDefault(joint_name, current_position, current_velocity);
      addTorque(joint_name, torque, ordered_names, torques);
    }

    const auto left_input =
      makeControllerInput(
        msg, state_index_by_name, left_steering_joints_, left_drive_joints_, dt, stamp);
    const auto right_input =
      makeControllerInput(
        msg, state_index_by_name, right_steering_joints_, right_drive_joints_, dt, stamp);
    if (!left_input.have_module_state || !right_input.have_module_state) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Joint state is missing one or more lower steering/drive positions or velocities");
    }

    const auto left_output = left_controller_->compute(left_input);
    const auto right_output = right_controller_->compute(right_input);
    appendLowerTorques(left_output, left_steering_joints_, left_drive_joints_, ordered_names, torques);
    appendLowerTorques(right_output, right_steering_joints_, right_drive_joints_, ordered_names, torques);

    JointState command;
    command.header.stamp = stamp;
    command.name.reserve(ordered_names.size());
    command.effort.reserve(ordered_names.size());
    for (const auto & joint_name : ordered_names) {
      command.name.push_back(joint_name);
      command.effort.push_back(torques.at(joint_name));
    }

    torque_pub_->publish(std::move(command));
  }

  const std::array<std::string, 2> left_steering_joints_{
    "left_F_turn_joint", "left_R_turn_joint"};
  const std::array<std::string, 2> left_drive_joints_{
    "left_F_wheel_joint", "left_R_wheel_joint"};
  const std::array<std::string, 2> right_steering_joints_{
    "right_F_turn_joint", "right_R_turn_joint"};
  const std::array<std::string, 2> right_drive_joints_{
    "right_F_wheel_joint", "right_R_wheel_joint"};

  std::vector<std::string> upper_joint_names_;
  std::vector<G1PDJointConfig> upper_joint_configs_;
  std::unique_ptr<G1PDController> upper_pd_controller_;
  std::unique_ptr<TwoWDTwoWSControllerCore> left_controller_;
  std::unique_ptr<TwoWDTwoWSControllerCore> right_controller_;

  PlanarVelocity latest_command_;
  rclcpp::Time last_command_time_{0, 0, RCL_ROS_TIME};
  bool have_command_{false};
  rclcpp::Duration command_timeout_{0, 0};

  double nominal_normal_force_per_wheel_{0.0};
  double startup_hold_s_{0.25};
  rclcpp::Time first_joint_state_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_joint_state_time_{0, 0, RCL_ROS_TIME};
  bool capture_initial_pose_as_default_{true};
  bool captured_initial_default_pose_{false};
  bool controller_started_{false};

  rclcpp::Publisher<JointState>::SharedPtr torque_pub_;
  rclcpp::Subscription<JointState>::SharedPtr joint_state_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_stamped_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    rclcpp::spin(std::make_shared<LowLevelControllerNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("low_level_controller_node"), "%s", error.what());
  }

  rclcpp::shutdown();
  return 0;
}
