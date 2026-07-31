#include <pinocchio/fwd.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <optional>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <lower_posture_controller/lower_posture_controller.hpp>
#include <placo/model/robot_wrapper.h>
#include <placo_arm_ik/placo_arm_ik_solver.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace
{

using lower_posture_controller::LowerPostureController;
using lower_posture_controller::LowerPostureControllerConfig;
using lower_posture_controller::LowerPostureInput;
using lower_posture_controller::LowerPostureOutput;
using lower_posture_controller::PicoPostureButtons;
using placo::model::RobotWrapper;
using placo_arm_ik::PlacoArmIkSolver;
using placo_arm_ik::PlacoArmIkSolverParams;

struct NodeConfig
{
  LowerPostureControllerConfig lower;
  PlacoArmIkSolverParams left_arm;
  PlacoArmIkSolverParams right_arm;

  std::string full_urdf_path;
  std::string torso_frame = "torso_link";
  std::string joy_topic = "/pico/buttons";
  std::string joint_state_topic = "/joint_states";
  std::string output_joint_state_topic = "/joint_states";
  std::string world_frame = "world";
  std::string left_hand_target_frame = "g1_left_hand_target";
  std::string right_hand_target_frame = "g1_right_hand_target";
  std::string left_elbow_target_frame = "g1_left_elbow_target";
  std::string right_elbow_target_frame = "g1_right_elbow_target";

  std::vector<std::string> output_joint_names;
  std::vector<double> initial_lower_positions;

  bool self_integrate_when_no_joint_state = true;
  bool publish_base_tf = true;
  bool publish_projection = true;
  bool scale_arm_update_when_outside = true;
  bool hold_arm_update_when_outside = true;
  double publish_rate_hz = 50.0;
  double initial_base_height = 0.72;
  double joint_state_timeout_s = 0.5;
  double target_timeout_s = 0.4;
  double projection_z = 0.0;
  double arm_acceptance_max_position_error = 0.20;
  double arm_acceptance_max_orientation_error = 1.20;
  double arm_acceptance_max_joint_delta = 0.50;
  int arm_steps_per_tick = 2;
  int support_filter_iterations = 12;
};

std::vector<std::string> lowerJointNames()
{
  return {
    "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
    "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
    "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
    "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
  };
}

std::vector<std::string> leftArmJointNames()
{
  return {
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
    "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint",
    "left_wrist_yaw_joint",
  };
}

std::vector<std::string> rightArmJointNames()
{
  return {
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
    "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint",
    "right_wrist_yaw_joint",
  };
}

std::vector<std::string> g1ActuatedJointNames()
{
  auto names = lowerJointNames();
  names.insert(names.end(), {"waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"});
  const auto left_arm = leftArmJointNames();
  const auto right_arm = rightArmJointNames();
  names.insert(names.end(), left_arm.begin(), left_arm.end());
  names.insert(names.end(), right_arm.begin(), right_arm.end());
  return names;
}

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

double numericParameterValue(const std::string & name, const rclcpp::ParameterValue & value)
{
  switch (value.get_type()) {
    case rclcpp::ParameterType::PARAMETER_DOUBLE:
      return value.get<double>();
    case rclcpp::ParameterType::PARAMETER_INTEGER:
      return static_cast<double>(value.get<int64_t>());
    case rclcpp::ParameterType::PARAMETER_NOT_SET:
      throw std::runtime_error("parameter '" + name + "' must be set");
    default:
      throw std::runtime_error("parameter '" + name + "' must be numeric");
  }
}

double cross(const Eigen::Vector2d & origin, const Eigen::Vector2d & a, const Eigen::Vector2d & b)
{
  return (a.x() - origin.x()) * (b.y() - origin.y()) -
         (a.y() - origin.y()) * (b.x() - origin.x());
}

bool pointInsideConvexPolygon(const Eigen::Vector2d & point, const std::vector<Eigen::Vector2d> & polygon)
{
  if (polygon.size() < 3) {
    return false;
  }
  double sign = 0.0;
  for (size_t i = 0; i < polygon.size(); ++i) {
    const auto & a = polygon[i];
    const auto & b = polygon[(i + 1) % polygon.size()];
    const double edge_cross = cross(a, b, point);
    if (std::abs(edge_cross) < 1e-9) {
      continue;
    }
    if (sign == 0.0) {
      sign = edge_cross;
    } else if (sign * edge_cross < 0.0) {
      return false;
    }
  }
  return true;
}

std::vector<double> interpolateJoints(
  const std::vector<double> & from,
  const std::vector<double> & to,
  double alpha)
{
  std::vector<double> out = from;
  for (size_t i = 0; i < out.size() && i < to.size(); ++i) {
    out[i] = from[i] + alpha * (to[i] - from[i]);
  }
  return out;
}

geometry_msgs::msg::Pose eigenToPoseMsg(const Eigen::Affine3d & transform)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = transform.translation().x();
  pose.position.y = transform.translation().y();
  pose.position.z = transform.translation().z();
  const Eigen::Quaterniond q(transform.rotation());
  pose.orientation.w = q.w();
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  return pose;
}

geometry_msgs::msg::Point projectedPointMsg(const Eigen::Vector3d & point, double z)
{
  geometry_msgs::msg::Point msg;
  msg.x = point.x();
  msg.y = point.y();
  msg.z = z;
  return msg;
}

Eigen::Affine3d transformMsgToEigen(const geometry_msgs::msg::TransformStamped & msg)
{
  Eigen::Affine3d out = Eigen::Affine3d::Identity();
  out.translation() = Eigen::Vector3d(
    msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z);
  Eigen::Quaterniond q(
    msg.transform.rotation.w, msg.transform.rotation.x,
    msg.transform.rotation.y, msg.transform.rotation.z);
  if (q.norm() < 1e-9) {
    q = Eigen::Quaterniond::Identity();
  }
  out.linear() = q.normalized().toRotationMatrix();
  return out;
}

double orientationDistance(const Eigen::Matrix3d & lhs, const Eigen::Matrix3d & rhs)
{
  return std::abs(Eigen::AngleAxisd(lhs.transpose() * rhs).angle());
}

geometry_msgs::msg::TransformStamped eigenToTransformMsg(
  const rclcpp::Time & stamp,
  const std::string & parent_frame,
  const std::string & child_frame,
  const Eigen::Affine3d & transform)
{
  geometry_msgs::msg::TransformStamped msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = parent_frame;
  msg.child_frame_id = child_frame;
  msg.transform.translation.x = transform.translation().x();
  msg.transform.translation.y = transform.translation().y();
  msg.transform.translation.z = transform.translation().z();
  const Eigen::Quaterniond q(transform.rotation());
  msg.transform.rotation.w = q.w();
  msg.transform.rotation.x = q.x();
  msg.transform.rotation.y = q.y();
  msg.transform.rotation.z = q.z();
  return msg;
}

std::vector<std::vector<std::string>> projectionChains()
{
  return {
    {"pelvis", "torso_link", "head_link"},
    {"pelvis", "left_hip_pitch_link", "left_hip_roll_link", "left_hip_yaw_link",
      "left_knee_link", "left_ankle_pitch_link", "left_ankle_roll_link"},
    {"pelvis", "right_hip_pitch_link", "right_hip_roll_link", "right_hip_yaw_link",
      "right_knee_link", "right_ankle_pitch_link", "right_ankle_roll_link"},
    {"torso_link", "left_shoulder_pitch_link", "left_shoulder_roll_link",
      "left_shoulder_yaw_link", "left_elbow_link", "left_wrist_roll_link",
      "left_wrist_pitch_link", "left_wrist_yaw_link"},
    {"torso_link", "right_shoulder_pitch_link", "right_shoulder_roll_link",
      "right_shoulder_yaw_link", "right_elbow_link", "right_wrist_roll_link",
      "right_wrist_pitch_link", "right_wrist_yaw_link"},
  };
}

}  // namespace

class FullIkSolverNode final : public rclcpp::Node
{
public:
  FullIkSolverNode()
  : Node("full_ik_solver"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_),
    tf_broadcaster_(std::make_unique<tf2_ros::TransformBroadcaster>(*this))
  {
    config_ = loadConfig();
    lower_solver_ = std::make_unique<LowerPostureController>(config_.lower);
    left_arm_solver_ = std::make_unique<PlacoArmIkSolver>(config_.left_arm);
    right_arm_solver_ = std::make_unique<PlacoArmIkSolver>(config_.right_arm);

    const auto clean_urdf = stripGeometryBlocks(readFile(config_.full_urdf_path));
    robot_ = std::make_unique<RobotWrapper>(
      config_.full_urdf_path, RobotWrapper::Flags::IGNORE_COLLISIONS, clean_urdf);
    robot_->reset();
    robot_->update_kinematics();
    const auto frames = robot_->frame_names();
    available_frames_.insert(frames.begin(), frames.end());

    latest_lower_positions_ = config_.initial_lower_positions;
    latest_left_arm_positions_.assign(config_.left_arm.joint_names.size(), 0.0);
    latest_right_arm_positions_.assign(config_.right_arm.joint_names.size(), 0.0);
    output_joint_positions_.assign(config_.output_joint_names.size(), 0.0);
    output_joint_velocities_.assign(config_.output_joint_names.size(), 0.0);
    syncOutputJointState(config_.lower.joint_names, latest_lower_positions_, {});
    syncOutputJointState(config_.left_arm.joint_names, latest_left_arm_positions_, {});
    syncOutputJointState(config_.right_arm.joint_names, latest_right_arm_positions_, {});

    joy_sub_ = create_subscription<sensor_msgs::msg::Joy>(
      config_.joy_topic, 10,
      [this](const sensor_msgs::msg::Joy::SharedPtr msg) { handleJoy(msg); });
    joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      config_.joint_state_topic, 10,
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) { handleJointState(msg); });

    joint_state_pub_ = create_publisher<sensor_msgs::msg::JointState>(
      config_.output_joint_state_topic, 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("/full_ik/status", 10);
    base_target_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/full_ik/base_target", 10);
    left_hand_target_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/full_ik/left_hand_target", 10);
    right_hand_target_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/full_ik/right_hand_target", 10);
    com_pub_ = create_publisher<geometry_msgs::msg::PointStamped>("/full_ik/com", 10);
    polygon_pub_ = create_publisher<geometry_msgs::msg::PolygonStamped>("/full_ik/support_polygon", 10);
    projection_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/full_ik/g1_xy_projection", 10);

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / config_.publish_rate_hz),
      [this]() { update(); });

    RCLCPP_INFO(
      get_logger(), "full_ik_solver ready: output=%s joy=%s rate=%.1fHz",
      config_.output_joint_state_topic.c_str(), config_.joy_topic.c_str(), config_.publish_rate_hz);
  }

private:
  struct ArmFilterResult
  {
    std::vector<double> left;
    std::vector<double> right;
    double alpha = 0.0;
  };

  struct ArmIkResult
  {
    std::vector<double> positions;
    std::optional<Eigen::Affine3d> target_world;
    std::string failure_reason;
    bool has_target = false;
  };

  NodeConfig loadConfig()
  {
    NodeConfig config;
    const auto g1_share = ament_index_cpp::get_package_share_directory("g1_description");
    config.full_urdf_path = declare_parameter<std::string>(
      "robot.full_urdf_path", g1_share + "/urdf/g1_29dof.urdf");
    const auto left_arm_urdf = declare_parameter<std::string>(
      "robot.left_arm_urdf_path", g1_share + "/urdf/g1_left_arm.urdf");
    const auto right_arm_urdf = declare_parameter<std::string>(
      "robot.right_arm_urdf_path", g1_share + "/urdf/g1_right_arm.urdf");

    config.lower.urdf_path = config.full_urdf_path;
    config.lower.base_frame = declare_parameter<std::string>("robot.base_frame", "pelvis");
    config.torso_frame = declare_parameter<std::string>("robot.torso_frame", config.torso_frame);
    config.lower.left_foot_frame = declare_parameter<std::string>(
      "robot.left_foot_frame", "left_ankle_roll_link");
    config.lower.right_foot_frame = declare_parameter<std::string>(
      "robot.right_foot_frame", "right_ankle_roll_link");
    config.lower.joint_names = declare_parameter<std::vector<std::string>>(
      "robot.lower_joint_names", lowerJointNames());
    config.left_arm.joint_names = declare_parameter<std::vector<std::string>>(
      "robot.left_arm_joint_names", leftArmJointNames());
    config.right_arm.joint_names = declare_parameter<std::vector<std::string>>(
      "robot.right_arm_joint_names", rightArmJointNames());
    config.output_joint_names = declare_parameter<std::vector<std::string>>(
      "robot.output_joint_names", g1ActuatedJointNames());
    config.initial_lower_positions = declare_parameter<std::vector<double>>(
      "robot.initial_lower_positions",
      {-0.2, 0.0, 0.0, 0.4, -0.2, 0.0, -0.2, 0.0, 0.0, 0.4, -0.2, 0.0});

    config.joy_topic = declare_parameter<std::string>("topics.joy", config.joy_topic);
    config.joint_state_topic = declare_parameter<std::string>("topics.joint_state", config.joint_state_topic);
    config.output_joint_state_topic = declare_parameter<std::string>(
      "topics.output_joint_state", config.output_joint_state_topic);
    config.world_frame = declare_parameter<std::string>("frames.world", config.world_frame);
    config.left_hand_target_frame = declare_parameter<std::string>(
      "frames.left_hand_target", config.left_hand_target_frame);
    config.right_hand_target_frame = declare_parameter<std::string>(
      "frames.right_hand_target", config.right_hand_target_frame);
    config.left_elbow_target_frame = declare_parameter<std::string>(
      "frames.left_elbow_target", config.left_elbow_target_frame);
    config.right_elbow_target_frame = declare_parameter<std::string>(
      "frames.right_elbow_target", config.right_elbow_target_frame);

    config.self_integrate_when_no_joint_state = declare_parameter<bool>(
      "input.self_integrate_when_no_joint_state", config.self_integrate_when_no_joint_state);
    config.joint_state_timeout_s = declareNumericParameter(
      "input.joint_state_timeout_s", config.joint_state_timeout_s);
    config.target_timeout_s = declareNumericParameter("input.target_timeout_s", config.target_timeout_s);
    config.publish_base_tf = declare_parameter<bool>("output.publish_base_tf", config.publish_base_tf);
    config.publish_projection = declare_parameter<bool>("output.publish_projection", config.publish_projection);
    config.projection_z = declareNumericParameter("output.projection_z", config.projection_z);
    config.publish_rate_hz = declareNumericParameter("publish_rate_hz", config.publish_rate_hz);
    config.initial_base_height = declareNumericParameter("initial_base_height", config.initial_base_height);

    config.lower.solver_hz = declareNumericParameter("lower_solver.hz", config.lower.solver_hz);
    config.lower.solver_iterations = static_cast<int>(
      declareNumericParameter("lower_solver.iterations", config.lower.solver_iterations));
    config.lower.joint_velocity_limit = declareNumericParameter(
      "lower_solver.joint_velocity_limit", config.lower.joint_velocity_limit);
    config.lower.enforce_joint_limits = declare_parameter<bool>(
      "lower_solver.enforce_joint_limits", config.lower.enforce_joint_limits);
    config.lower.enforce_velocity_limits = declare_parameter<bool>(
      "lower_solver.enforce_velocity_limits", config.lower.enforce_velocity_limits);
    config.lower.foot_position_weight = declareNumericParameter(
      "lower_solver.weights.foot_position", config.lower.foot_position_weight);
    config.lower.flat_orientation_weight = declareNumericParameter(
      "lower_solver.weights.flat_orientation", config.lower.flat_orientation_weight);
    config.lower.regularization_weight = declareNumericParameter(
      "lower_solver.weights.regularization", config.lower.regularization_weight);

    config.lower.base_height_increment = declareNumericParameter(
      "commands.base_height_increment", config.lower.base_height_increment);
    config.lower.foot_spacing_increment = declareNumericParameter(
      "commands.foot_spacing_increment", config.lower.foot_spacing_increment);
    config.lower.min_base_height = declareNumericParameter("commands.min_base_height", config.lower.min_base_height);
    config.lower.max_base_height = declareNumericParameter("commands.max_base_height", config.lower.max_base_height);
    config.lower.min_foot_spacing = declareNumericParameter("commands.min_foot_spacing", config.lower.min_foot_spacing);
    config.lower.max_foot_spacing = declareNumericParameter("commands.max_foot_spacing", config.lower.max_foot_spacing);
    config.lower.button_debounce_s = declareNumericParameter(
      "commands.button_debounce_s", config.lower.button_debounce_s);

    config.lower.foot_polygon_x_min = declareNumericParameter(
      "support_polygon.foot_x_min", config.lower.foot_polygon_x_min);
    config.lower.foot_polygon_x_max = declareNumericParameter(
      "support_polygon.foot_x_max", config.lower.foot_polygon_x_max);
    config.lower.foot_polygon_y_half_width = declareNumericParameter(
      "support_polygon.foot_y_half_width", config.lower.foot_polygon_y_half_width);
    config.lower.com_margin = declareNumericParameter("support_polygon.com_margin", config.lower.com_margin);
    config.scale_arm_update_when_outside = declare_parameter<bool>(
      "support_polygon.scale_arm_update_when_outside", config.scale_arm_update_when_outside);
    config.hold_arm_update_when_outside = declare_parameter<bool>(
      "support_polygon.hold_arm_update_when_outside", config.hold_arm_update_when_outside);
    config.support_filter_iterations = static_cast<int>(
      declareNumericParameter("support_polygon.filter_iterations", config.support_filter_iterations));

    config.left_arm.urdf_path = left_arm_urdf;
    config.right_arm.urdf_path = right_arm_urdf;
    config.left_arm.ee_frame = declare_parameter<std::string>("robot.left_hand_frame", "left_wrist_yaw_link");
    config.right_arm.ee_frame = declare_parameter<std::string>("robot.right_hand_frame", "right_wrist_yaw_link");
    config.left_arm.elbow_frame = declare_parameter<std::string>("robot.left_elbow_frame", "left_elbow_link");
    config.right_arm.elbow_frame = declare_parameter<std::string>("robot.right_elbow_frame", "right_elbow_link");
    config.left_arm.hz = declareNumericParameter("arm_solver.hz", 500.0);
    config.right_arm.hz = config.left_arm.hz;
    config.left_arm.joint_velocity_limit = declareNumericParameter("arm_solver.joint_velocity_limit", 3.0);
    config.right_arm.joint_velocity_limit = config.left_arm.joint_velocity_limit;
    config.arm_steps_per_tick = static_cast<int>(declareNumericParameter("arm_solver.steps_per_tick", 2));
    config.left_arm.use_elbow_task = declare_parameter<bool>("arm_solver.use_elbow_targets", false);
    config.right_arm.use_elbow_task = config.left_arm.use_elbow_task;
    config.left_arm.position_weight = declareNumericParameter("arm_solver.weights.position", 2.0);
    config.right_arm.position_weight = config.left_arm.position_weight;
    config.left_arm.orientation_weight = declareNumericParameter("arm_solver.weights.orientation", 0.06);
    config.right_arm.orientation_weight = config.left_arm.orientation_weight;
    config.left_arm.elbow_position_weight = declareNumericParameter("arm_solver.weights.elbow_position", 0.25);
    config.right_arm.elbow_position_weight = config.left_arm.elbow_position_weight;
    config.left_arm.regularization_weight = declareNumericParameter("arm_solver.weights.regularization", 0.0001);
    config.right_arm.regularization_weight = config.left_arm.regularization_weight;
    config.left_arm.position_deadband = declareNumericParameter("arm_solver.deadband.position", 0.01);
    config.right_arm.position_deadband = config.left_arm.position_deadband;
    config.left_arm.orientation_deadband = declareNumericParameter("arm_solver.deadband.orientation", 0.01);
    config.right_arm.orientation_deadband = config.left_arm.orientation_deadband;
    config.left_arm.elbow_position_deadband = declareNumericParameter("arm_solver.deadband.elbow_position", 0.015);
    config.right_arm.elbow_position_deadband = config.left_arm.elbow_position_deadband;
    config.arm_acceptance_max_position_error = declareNumericParameter(
      "arm_solver.acceptance.max_position_error", config.arm_acceptance_max_position_error);
    config.arm_acceptance_max_orientation_error = declareNumericParameter(
      "arm_solver.acceptance.max_orientation_error", config.arm_acceptance_max_orientation_error);
    config.arm_acceptance_max_joint_delta = declareNumericParameter(
      "arm_solver.acceptance.max_joint_delta", config.arm_acceptance_max_joint_delta);

    if (config.publish_rate_hz <= 0.0 || config.arm_steps_per_tick < 0 ||
      config.support_filter_iterations <= 0)
    {
      throw std::runtime_error(
        "publish_rate_hz, support filter iterations, and arm_solver.steps_per_tick must be valid");
    }
    if (config.arm_acceptance_max_position_error < 0.0 ||
      config.arm_acceptance_max_orientation_error < 0.0 ||
      config.arm_acceptance_max_joint_delta < 0.0)
    {
      throw std::runtime_error("arm_solver.acceptance thresholds must be non-negative");
    }
    return config;
  }

  double declareNumericParameter(const std::string & name, double default_value)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.dynamic_typing = true;
    return numericParameterValue(name, declare_parameter(name, rclcpp::ParameterValue(default_value), descriptor));
  }

  void handleJoy(const sensor_msgs::msg::Joy::SharedPtr msg)
  {
    PicoPostureButtons buttons;
    if (msg->buttons.size() > 0) buttons.a = msg->buttons[0] != 0;
    if (msg->buttons.size() > 1) buttons.b = msg->buttons[1] != 0;
    if (msg->buttons.size() > 2) buttons.x = msg->buttons[2] != 0;
    if (msg->buttons.size() > 3) buttons.y = msg->buttons[3] != 0;
    {
      std::lock_guard<std::mutex> lock(input_mutex_);
      latest_buttons_ = buttons;
    }
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "pico buttons: A=%d B=%d X=%d Y=%d",
      buttons.a ? 1 : 0, buttons.b ? 1 : 0, buttons.x ? 1 : 0, buttons.y ? 1 : 0);
  }

  void handleJointState(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    std::unordered_map<std::string, double> values;
    for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
      values[msg->name[i]] = msg->position[i];
    }

    std::lock_guard<std::mutex> lock(input_mutex_);
    updateSubset(config_.lower.joint_names, values, latest_lower_positions_);
    updateSubset(config_.left_arm.joint_names, values, latest_left_arm_positions_);
    updateSubset(config_.right_arm.joint_names, values, latest_right_arm_positions_);
    for (size_t i = 0; i < config_.output_joint_names.size(); ++i) {
      const auto it = values.find(config_.output_joint_names[i]);
      if (it != values.end()) {
        output_joint_positions_[i] = it->second;
      }
    }
    last_joint_state_time_ = now();
    received_joint_state_ = true;
  }

  void update()
  {
    PicoPostureButtons buttons;
    std::vector<double> lower_seed;
    std::vector<double> left_seed;
    std::vector<double> right_seed;
    {
      std::lock_guard<std::mutex> lock(input_mutex_);
      buttons = latest_buttons_;
      lower_seed = latest_lower_positions_;
      left_seed = latest_left_arm_positions_;
      right_seed = latest_right_arm_positions_;
    }

    LowerPostureInput lower_input;
    lower_input.base_pose = currentBasePose();
    lower_input.left_foot_pose = currentFootPose(config_.lower.left_foot_frame);
    lower_input.right_foot_pose = currentFootPose(config_.lower.right_foot_frame);
    lower_input.joint_positions = lower_seed;
    lower_input.buttons = buttons;
    lower_input.time = now().seconds();

    auto lower_output = lower_solver_->compute(lower_input);

    setRobotState(lower_output.base_target, lower_output.joint_positions, left_seed, right_seed);
    const auto torso_world = getFrame(config_.torso_frame).value_or(Eigen::Affine3d::Identity());

    auto left_result = runArmIk(
      *left_arm_solver_, config_.left_arm.joint_names, left_seed,
      config_.left_hand_target_frame, config_.left_elbow_target_frame, torso_world);
    auto right_result = runArmIk(
      *right_arm_solver_, config_.right_arm.joint_names, right_seed,
      config_.right_hand_target_frame, config_.right_elbow_target_frame, torso_world);
    auto left_candidate = left_result.positions;
    auto right_candidate = right_result.positions;

    setRobotState(lower_output.base_target, lower_output.joint_positions, left_candidate, right_candidate);
    auto com = robot_->com_world();
    const auto support_polygon = lower_output.support_polygon;
    bool support_ok = pointInsideConvexPolygon(Eigen::Vector2d(com.x(), com.y()), support_polygon);
    std::string status = std::string("lower=") + lower_posture_controller::toString(lower_output.status);

    if (!armCandidateAccepted(
        "left", config_.left_arm.ee_frame, left_seed, left_result, status))
    {
      left_candidate = accepted_arms_ ? accepted_left_arm_positions_ : left_seed;
      setRobotState(lower_output.base_target, lower_output.joint_positions, left_candidate, right_candidate);
      com = robot_->com_world();
      support_ok = pointInsideConvexPolygon(Eigen::Vector2d(com.x(), com.y()), support_polygon);
    }
    if (!armCandidateAccepted(
        "right", config_.right_arm.ee_frame, right_seed, right_result, status))
    {
      right_candidate = accepted_arms_ ? accepted_right_arm_positions_ : right_seed;
      setRobotState(lower_output.base_target, lower_output.joint_positions, left_candidate, right_candidate);
      com = robot_->com_world();
      support_ok = pointInsideConvexPolygon(Eigen::Vector2d(com.x(), com.y()), support_polygon);
    }

    if (!support_ok && config_.scale_arm_update_when_outside && accepted_arms_) {
      const auto filtered = filterArmUpdateInsideSupport(
        lower_output, left_candidate, right_candidate, support_polygon);
      if (filtered.has_value()) {
        left_candidate = filtered->left;
        right_candidate = filtered->right;
        setRobotState(lower_output.base_target, lower_output.joint_positions, left_candidate, right_candidate);
        com = robot_->com_world();
        support_ok = pointInsideConvexPolygon(Eigen::Vector2d(com.x(), com.y()), support_polygon);
        std::ostringstream alpha_stream;
        alpha_stream << std::fixed << std::setprecision(2) << filtered->alpha;
        status += "; support filter scaled arm update alpha=" + alpha_stream.str();
      }
    }

    if (!support_ok && config_.hold_arm_update_when_outside) {
      left_candidate = accepted_arms_ ? accepted_left_arm_positions_ : left_seed;
      right_candidate = accepted_arms_ ? accepted_right_arm_positions_ : right_seed;
      setRobotState(lower_output.base_target, lower_output.joint_positions, left_candidate, right_candidate);
      com = robot_->com_world();
      support_ok = pointInsideConvexPolygon(Eigen::Vector2d(com.x(), com.y()), support_polygon);
      status += "; support filter held arm update";
    }
    if (!support_ok) {
      status += "; WARNING CoM outside support polygon";
    } else {
      accepted_left_arm_positions_ = left_candidate;
      accepted_right_arm_positions_ = right_candidate;
      accepted_arms_ = true;
    }

    publishAll(lower_output, left_candidate, right_candidate, com, support_polygon, status);
    selfIntegrateIfNeeded(lower_output.joint_positions, left_candidate, right_candidate);
  }

  ArmIkResult runArmIk(
    PlacoArmIkSolver & solver,
    const std::vector<std::string> & joint_names,
    const std::vector<double> & seed,
    const std::string & hand_target_frame,
    const std::string & elbow_target_frame,
    const Eigen::Affine3d & torso_world)
  {
    ArmIkResult result;
    result.positions = seed;
    try {
      solver.setJointPositions(seed);
      const auto hand_world = lookupTarget(hand_target_frame);
      if (!hand_world.has_value()) {
        return result;
      }
      result.has_target = true;
      result.target_world = hand_world;
      solver.setTargetPose(torso_world.inverse() * hand_world.value());

      if (config_.left_arm.use_elbow_task) {
        const auto elbow_world = lookupTarget(elbow_target_frame);
        if (elbow_world.has_value()) {
          solver.setElbowTargetPosition((torso_world.inverse() * elbow_world.value()).translation());
        }
      }

      for (int i = 0; i < config_.arm_steps_per_tick; ++i) {
        solver.step();
      }
      auto out = solver.jointPositions();
      if (out.size() != joint_names.size()) {
        result.failure_reason = "size mismatch";
        return result;
      }
      result.positions = std::move(out);
    } catch (const std::exception & e) {
      result.failure_reason = e.what();
      return result;
    }
    return result;
  }

  bool armCandidateAccepted(
    const std::string & side,
    const std::string & ee_frame,
    const std::vector<double> & seed,
    const ArmIkResult & result,
    std::string & status)
  {
    if (!result.failure_reason.empty()) {
      status += "; " + side + " arm IK rejected: " + result.failure_reason;
      return false;
    }
    if (!result.has_target) {
      return true;
    }
    if (result.positions.size() != seed.size()) {
      status += "; " + side + " arm IK rejected: size mismatch";
      return false;
    }
    double max_delta = 0.0;
    for (size_t i = 0; i < result.positions.size(); ++i) {
      if (!std::isfinite(result.positions[i])) {
        status += "; " + side + " arm IK rejected: non-finite joint";
        return false;
      }
      max_delta = std::max(max_delta, std::abs(result.positions[i] - seed[i]));
    }
    if (max_delta > config_.arm_acceptance_max_joint_delta) {
      status += "; " + side + " arm IK rejected: joint jump";
      return false;
    }

    const auto ee_world = getFrame(ee_frame);
    if (!ee_world.has_value() || !result.target_world.has_value()) {
      status += "; " + side + " arm IK rejected: missing frame";
      return false;
    }
    const double position_error =
      (ee_world->translation() - result.target_world->translation()).norm();
    const double orientation_error =
      orientationDistance(ee_world->rotation(), result.target_world->rotation());
    if (position_error > config_.arm_acceptance_max_position_error ||
      orientation_error > config_.arm_acceptance_max_orientation_error)
    {
      status += "; " + side + " arm IK rejected: target error too large";
      return false;
    }
    return true;
  }

  std::optional<ArmFilterResult> filterArmUpdateInsideSupport(
    const LowerPostureOutput & lower_output,
    const std::vector<double> & candidate_left,
    const std::vector<double> & candidate_right,
    const std::vector<Eigen::Vector2d> & support_polygon)
  {
    if (!accepted_arms_) {
      return std::nullopt;
    }

    setRobotState(
      lower_output.base_target, lower_output.joint_positions,
      accepted_left_arm_positions_, accepted_right_arm_positions_);
    auto com = robot_->com_world();
    if (!pointInsideConvexPolygon(Eigen::Vector2d(com.x(), com.y()), support_polygon)) {
      return std::nullopt;
    }

    double lower = 0.0;
    double upper = 1.0;
    for (int i = 0; i < config_.support_filter_iterations; ++i) {
      const double alpha = 0.5 * (lower + upper);
      const auto left = interpolateJoints(accepted_left_arm_positions_, candidate_left, alpha);
      const auto right = interpolateJoints(accepted_right_arm_positions_, candidate_right, alpha);
      setRobotState(lower_output.base_target, lower_output.joint_positions, left, right);
      com = robot_->com_world();
      if (pointInsideConvexPolygon(Eigen::Vector2d(com.x(), com.y()), support_polygon)) {
        lower = alpha;
      } else {
        upper = alpha;
      }
    }

    ArmFilterResult result;
    result.alpha = lower;
    result.left = interpolateJoints(accepted_left_arm_positions_, candidate_left, lower);
    result.right = interpolateJoints(accepted_right_arm_positions_, candidate_right, lower);
    return result;
  }

  std::optional<Eigen::Affine3d> lookupTarget(const std::string & frame)
  {
    try {
      const auto tf = tf_buffer_.lookupTransform(config_.world_frame, frame, tf2::TimePointZero);
      if (tf.header.stamp.sec != 0 || tf.header.stamp.nanosec != 0) {
        const rclcpp::Time stamp(tf.header.stamp);
        if ((now() - stamp).seconds() > config_.target_timeout_s) {
          return std::nullopt;
        }
      }
      return transformMsgToEigen(tf);
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
  }

  Eigen::Affine3d currentBasePose()
  {
    if (last_lower_output_.joint_positions.empty()) {
      Eigen::Affine3d base = Eigen::Affine3d::Identity();
      base.translation().z() = config_.initial_base_height;
      return base;
    }
    return last_lower_output_.base_target;
  }

  Eigen::Affine3d currentFootPose(const std::string & frame)
  {
    if (last_lower_output_.joint_positions.empty()) {
      return Eigen::Affine3d::Identity();
    }
    if (frame == config_.lower.left_foot_frame) {
      return last_lower_output_.left_foot_target;
    }
    return last_lower_output_.right_foot_target;
  }

  void setRobotState(
    const Eigen::Affine3d & base,
    const std::vector<double> & lower,
    const std::vector<double> & left_arm,
    const std::vector<double> & right_arm)
  {
    robot_->set_T_world_fbase(base);
    setRobotJoints(config_.lower.joint_names, lower);
    setRobotJoints(config_.left_arm.joint_names, left_arm);
    setRobotJoints(config_.right_arm.joint_names, right_arm);
    robot_->update_kinematics();
  }

  void setRobotJoints(const std::vector<std::string> & names, const std::vector<double> & values)
  {
    for (size_t i = 0; i < names.size() && i < values.size(); ++i) {
      robot_->set_joint(names[i], values[i]);
    }
  }

  std::optional<Eigen::Affine3d> getFrame(const std::string & frame)
  {
    if (available_frames_.find(frame) == available_frames_.end()) {
      return std::nullopt;
    }
    return robot_->get_T_world_frame(frame);
  }

  void publishAll(
    const LowerPostureOutput & lower_output,
    const std::vector<double> & left_arm,
    const std::vector<double> & right_arm,
    const Eigen::Vector3d & com,
    const std::vector<Eigen::Vector2d> & support_polygon,
    const std::string & status_text)
  {
    const auto stamp = now();
    last_lower_output_ = lower_output;

    {
      std::lock_guard<std::mutex> lock(input_mutex_);
      syncOutputJointState(config_.lower.joint_names, lower_output.joint_positions, lower_output.joint_velocities);
      syncOutputJointState(config_.left_arm.joint_names, left_arm, {});
      syncOutputJointState(config_.right_arm.joint_names, right_arm, {});
    }

    sensor_msgs::msg::JointState joint_state;
    joint_state.header.stamp = stamp;
    joint_state.name = config_.output_joint_names;
    joint_state.position = output_joint_positions_;
    joint_state.velocity = output_joint_velocities_;
    joint_state_pub_->publish(joint_state);

    if (config_.publish_base_tf) {
      tf_broadcaster_->sendTransform(eigenToTransformMsg(
        stamp, config_.world_frame, config_.lower.base_frame, lower_output.base_target));
    }

    publishPose(base_target_pub_, stamp, config_.world_frame, lower_output.base_target);
    if (const auto left_target = lookupTarget(config_.left_hand_target_frame)) {
      publishPose(left_hand_target_pub_, stamp, config_.world_frame, left_target.value());
    }
    if (const auto right_target = lookupTarget(config_.right_hand_target_frame)) {
      publishPose(right_hand_target_pub_, stamp, config_.world_frame, right_target.value());
    }

    geometry_msgs::msg::PointStamped com_msg;
    com_msg.header.stamp = stamp;
    com_msg.header.frame_id = config_.world_frame;
    com_msg.point.x = com.x();
    com_msg.point.y = com.y();
    com_msg.point.z = com.z();
    com_pub_->publish(com_msg);

    geometry_msgs::msg::PolygonStamped polygon_msg;
    polygon_msg.header.stamp = stamp;
    polygon_msg.header.frame_id = config_.world_frame;
    for (const auto & point : support_polygon) {
      geometry_msgs::msg::Point32 p;
      p.x = static_cast<float>(point.x());
      p.y = static_cast<float>(point.y());
      p.z = 0.0f;
      polygon_msg.polygon.points.push_back(p);
    }
    polygon_pub_->publish(polygon_msg);
    publishProjection(stamp, com);

    std_msgs::msg::String status;
    status.data = status_text;
    status_pub_->publish(status);
  }

  void publishPose(
    const rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr & publisher,
    const rclcpp::Time & stamp,
    const std::string & frame,
    const Eigen::Affine3d & transform)
  {
    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = frame;
    msg.pose = eigenToPoseMsg(transform);
    publisher->publish(msg);
  }

  void publishProjection(const rclcpp::Time & stamp, const Eigen::Vector3d & com)
  {
    if (!config_.publish_projection) {
      return;
    }
    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker lines;
    lines.header.stamp = stamp;
    lines.header.frame_id = config_.world_frame;
    lines.ns = "g1_xy_projection";
    lines.id = 0;
    lines.type = visualization_msgs::msg::Marker::LINE_LIST;
    lines.action = visualization_msgs::msg::Marker::ADD;
    lines.pose.orientation.w = 1.0;
    lines.scale.x = 0.012;
    lines.color.g = 0.75f;
    lines.color.b = 1.0f;
    lines.color.a = 0.95f;
    lines.lifetime = rclcpp::Duration::from_seconds(0.25);

    visualization_msgs::msg::Marker points = lines;
    points.id = 1;
    points.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    points.scale.x = 0.035;
    points.scale.y = 0.035;
    points.scale.z = 0.035;
    points.color.r = 1.0f;
    points.color.g = 0.82f;
    points.color.b = 0.1f;

    for (const auto & chain : projectionChains()) {
      for (size_t i = 0; i < chain.size(); ++i) {
        const auto frame = getFrame(chain[i]);
        if (!frame.has_value()) {
          continue;
        }
        const auto point = frame.value().translation();
        if (chain[i] != config_.lower.base_frame) {
          points.points.push_back(projectedPointMsg(point, config_.projection_z));
        }
        if (i > 0) {
          const auto previous = getFrame(chain[i - 1]);
          if (previous.has_value()) {
            lines.points.push_back(projectedPointMsg(previous.value().translation(), config_.projection_z));
            lines.points.push_back(projectedPointMsg(point, config_.projection_z));
          }
        }
      }
    }

    visualization_msgs::msg::Marker com_marker;
    com_marker.header.stamp = stamp;
    com_marker.header.frame_id = config_.world_frame;
    com_marker.ns = "g1_xy_projection";
    com_marker.id = 2;
    com_marker.type = visualization_msgs::msg::Marker::SPHERE;
    com_marker.action = visualization_msgs::msg::Marker::ADD;
    com_marker.pose.position = projectedPointMsg(com, config_.projection_z);
    com_marker.pose.orientation.w = 1.0;
    com_marker.scale.x = 0.055;
    com_marker.scale.y = 0.055;
    com_marker.scale.z = 0.055;
    com_marker.color.r = 1.0f;
    com_marker.color.g = 0.15f;
    com_marker.color.b = 0.05f;
    com_marker.color.a = 0.95f;
    com_marker.lifetime = rclcpp::Duration::from_seconds(0.25);

    markers.markers.push_back(std::move(lines));
    markers.markers.push_back(std::move(points));
    markers.markers.push_back(std::move(com_marker));
    projection_pub_->publish(markers);
  }

  void selfIntegrateIfNeeded(
    const std::vector<double> & lower,
    const std::vector<double> & left_arm,
    const std::vector<double> & right_arm)
  {
    if (!config_.self_integrate_when_no_joint_state) {
      return;
    }
    if (received_joint_state_ && (now() - last_joint_state_time_).seconds() <= config_.joint_state_timeout_s) {
      return;
    }
    std::lock_guard<std::mutex> lock(input_mutex_);
    latest_lower_positions_ = lower;
    latest_left_arm_positions_ = left_arm;
    latest_right_arm_positions_ = right_arm;
  }

  void syncOutputJointState(
    const std::vector<std::string> & names,
    const std::vector<double> & positions,
    const std::vector<double> & velocities)
  {
    for (size_t source_index = 0; source_index < names.size(); ++source_index) {
      const auto it = std::find(config_.output_joint_names.begin(), config_.output_joint_names.end(), names[source_index]);
      if (it == config_.output_joint_names.end()) {
        continue;
      }
      const auto output_index = static_cast<size_t>(std::distance(config_.output_joint_names.begin(), it));
      if (source_index < positions.size()) {
        output_joint_positions_[output_index] = positions[source_index];
      }
      output_joint_velocities_[output_index] = source_index < velocities.size() ? velocities[source_index] : 0.0;
    }
  }

  void updateSubset(
    const std::vector<std::string> & names,
    const std::unordered_map<std::string, double> & values,
    std::vector<double> & output)
  {
    if (output.size() != names.size()) {
      output.assign(names.size(), 0.0);
    }
    for (size_t i = 0; i < names.size(); ++i) {
      const auto it = values.find(names[i]);
      if (it != values.end()) {
        output[i] = it->second;
      }
    }
  }

  NodeConfig config_;
  std::unique_ptr<LowerPostureController> lower_solver_;
  std::unique_ptr<PlacoArmIkSolver> left_arm_solver_;
  std::unique_ptr<PlacoArmIkSolver> right_arm_solver_;
  std::unique_ptr<RobotWrapper> robot_;
  std::set<std::string> available_frames_;

  std::mutex input_mutex_;
  PicoPostureButtons latest_buttons_;
  std::vector<double> latest_lower_positions_;
  std::vector<double> latest_left_arm_positions_;
  std::vector<double> latest_right_arm_positions_;
  std::vector<double> accepted_left_arm_positions_;
  std::vector<double> accepted_right_arm_positions_;
  std::vector<double> output_joint_positions_;
  std::vector<double> output_joint_velocities_;
  bool accepted_arms_ = false;
  bool received_joint_state_ = false;
  rclcpp::Time last_joint_state_time_{0, 0, RCL_ROS_TIME};
  LowerPostureOutput last_lower_output_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr base_target_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr left_hand_target_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr right_hand_target_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr com_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr polygon_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr projection_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<FullIkSolverNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("full_ik_solver"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
