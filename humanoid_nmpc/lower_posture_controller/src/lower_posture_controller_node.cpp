#include <algorithm>
#include <chrono>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Geometry>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "lower_posture_controller/lower_posture_controller.hpp"

namespace
{

using lower_posture_controller::LowerPostureController;
using lower_posture_controller::LowerPostureControllerConfig;
using lower_posture_controller::LowerPostureInput;
using lower_posture_controller::LowerPostureOutput;
using lower_posture_controller::PicoPostureButtons;

struct NodeConfig
{
  LowerPostureControllerConfig controller;
  std::string joy_topic = "/pico/buttons";
  std::string joint_state_topic = "/joint_states";
  std::string output_joint_state_topic = "/joint_states";
  std::string projection_topic = "/lower_posture/g1_xy_projection";
  std::string world_frame = "world";
  bool use_tf_poses = false;
  bool self_integrate_when_no_joint_state = true;
  bool publish_base_tf = true;
  bool publish_projection = true;
  double projection_z = 0.0;
  double publish_rate_hz = 50.0;
  double initial_base_height = 0.72;
  double joint_state_timeout_s = 0.5;
  std::vector<double> initial_joint_positions;
  std::vector<std::string> output_joint_names;
};

std::vector<std::string> lowerJointNames()
{
  return {
    "left_hip_pitch_joint",
    "left_hip_roll_joint",
    "left_hip_yaw_joint",
    "left_knee_joint",
    "left_ankle_pitch_joint",
    "left_ankle_roll_joint",
    "right_hip_pitch_joint",
    "right_hip_roll_joint",
    "right_hip_yaw_joint",
    "right_knee_joint",
    "right_ankle_pitch_joint",
    "right_ankle_roll_joint",
  };
}

std::vector<std::string> g1ActuatedJointNames()
{
  return {
    "left_hip_pitch_joint",
    "left_hip_roll_joint",
    "left_hip_yaw_joint",
    "left_knee_joint",
    "left_ankle_pitch_joint",
    "left_ankle_roll_joint",
    "right_hip_pitch_joint",
    "right_hip_roll_joint",
    "right_hip_yaw_joint",
    "right_knee_joint",
    "right_ankle_pitch_joint",
    "right_ankle_roll_joint",
    "waist_yaw_joint",
    "waist_roll_joint",
    "waist_pitch_joint",
    "left_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint",
    "left_elbow_joint",
    "left_wrist_roll_joint",
    "left_wrist_pitch_joint",
    "left_wrist_yaw_joint",
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_joint",
    "right_wrist_roll_joint",
    "right_wrist_pitch_joint",
    "right_wrist_yaw_joint",
  };
}

bool sameButtons(const PicoPostureButtons & lhs, const PicoPostureButtons & rhs)
{
  return lhs.a == rhs.a && lhs.b == rhs.b && lhs.x == rhs.x && lhs.y == rhs.y;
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

Eigen::Affine3d transformMsgToEigen(const geometry_msgs::msg::TransformStamped & msg)
{
  Eigen::Affine3d out = Eigen::Affine3d::Identity();
  out.translation() = Eigen::Vector3d(
    msg.transform.translation.x,
    msg.transform.translation.y,
    msg.transform.translation.z);
  Eigen::Quaterniond q(
    msg.transform.rotation.w,
    msg.transform.rotation.x,
    msg.transform.rotation.y,
    msg.transform.rotation.z);
  if (q.norm() < 1e-9) {
    q = Eigen::Quaterniond::Identity();
  }
  out.linear() = q.normalized().toRotationMatrix();
  return out;
}

}  // namespace

class LowerPostureControllerNode final : public rclcpp::Node
{
public:
  LowerPostureControllerNode()
  : Node("lower_posture_controller"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_),
    tf_broadcaster_(std::make_unique<tf2_ros::TransformBroadcaster>(*this))
  {
    config_ = loadConfig();
    controller_ = std::make_unique<LowerPostureController>(config_.controller);
    latest_joint_positions_ = config_.initial_joint_positions;
    output_joint_positions_.assign(config_.output_joint_names.size(), 0.0);
    output_joint_velocities_.assign(config_.output_joint_names.size(), 0.0);
    syncOutputJointState(config_.controller.joint_names, latest_joint_positions_, {});

    joy_sub_ = create_subscription<sensor_msgs::msg::Joy>(
      config_.joy_topic, 10,
      [this](const sensor_msgs::msg::Joy::SharedPtr msg) { handleJoy(msg); });
    joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      config_.joint_state_topic, 10,
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) { handleJointState(msg); });

    joint_state_pub_ = create_publisher<sensor_msgs::msg::JointState>(
      config_.output_joint_state_topic, 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("/lower_posture/status", 10);
    base_target_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      "/lower_posture/base_target", 10);
    left_foot_target_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      "/lower_posture/left_foot_target", 10);
    right_foot_target_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      "/lower_posture/right_foot_target", 10);
    com_pub_ = create_publisher<geometry_msgs::msg::PointStamped>("/lower_posture/com", 10);
    polygon_pub_ = create_publisher<geometry_msgs::msg::PolygonStamped>(
      "/lower_posture/support_polygon", 10);
    projection_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      config_.projection_topic, 10);

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / config_.publish_rate_hz),
      [this]() { update(); });

    RCLCPP_INFO(
      get_logger(),
      "lower_posture_controller ready: urdf=%s joy=%s output=%s rate=%.1fHz",
      config_.controller.urdf_path.c_str(), config_.joy_topic.c_str(),
      config_.output_joint_state_topic.c_str(), config_.publish_rate_hz);
  }

private:
  NodeConfig loadConfig()
  {
    NodeConfig config;
    const auto g1_share = ament_index_cpp::get_package_share_directory("g1_description");
    config.controller.urdf_path = declare_parameter<std::string>(
      "robot.urdf_path", g1_share + "/urdf/g1_29dof.urdf");
    config.controller.base_frame = declare_parameter<std::string>("robot.base_frame", "pelvis");
    config.controller.left_foot_frame = declare_parameter<std::string>(
      "robot.left_foot_frame", "left_ankle_roll_link");
    config.controller.right_foot_frame = declare_parameter<std::string>(
      "robot.right_foot_frame", "right_ankle_roll_link");
    config.controller.joint_names = declare_parameter<std::vector<std::string>>(
      "robot.joint_names", lowerJointNames());
    config.output_joint_names = declare_parameter<std::vector<std::string>>(
      "robot.output_joint_names", g1ActuatedJointNames());
    config.initial_joint_positions = declare_parameter<std::vector<double>>(
      "robot.initial_joint_positions",
      {-0.2, 0.0, 0.0, 0.4, -0.2, 0.0, -0.2, 0.0, 0.0, 0.4, -0.2, 0.0});

    config.joy_topic = declare_parameter<std::string>("topics.joy", config.joy_topic);
    config.joint_state_topic = declare_parameter<std::string>(
      "topics.joint_state", config.joint_state_topic);
    config.output_joint_state_topic = declare_parameter<std::string>(
      "topics.output_joint_state", config.output_joint_state_topic);
    config.projection_topic = declare_parameter<std::string>(
      "topics.projection", config.projection_topic);
    config.world_frame = declare_parameter<std::string>("frames.world", config.world_frame);
    config.use_tf_poses = declare_parameter<bool>("input.use_tf_poses", config.use_tf_poses);
    config.self_integrate_when_no_joint_state = declare_parameter<bool>(
      "input.self_integrate_when_no_joint_state", config.self_integrate_when_no_joint_state);
    config.publish_base_tf = declare_parameter<bool>(
      "output.publish_base_tf", config.publish_base_tf);
    config.publish_projection = declare_parameter<bool>(
      "output.publish_projection", config.publish_projection);
    config.projection_z = declareNumericParameter("output.projection_z", config.projection_z);
    config.joint_state_timeout_s = declareNumericParameter(
      "input.joint_state_timeout_s", config.joint_state_timeout_s);
    config.publish_rate_hz = declareNumericParameter("publish_rate_hz", config.publish_rate_hz);
    config.initial_base_height = declareNumericParameter(
      "initial_base_height", config.initial_base_height);

    config.controller.solver_hz = declareNumericParameter(
      "solver.hz", config.controller.solver_hz);
    config.controller.solver_iterations = static_cast<int>(
      declareNumericParameter("solver.iterations", config.controller.solver_iterations));
    config.controller.joint_velocity_limit = declareNumericParameter(
      "solver.joint_velocity_limit", config.controller.joint_velocity_limit);
    config.controller.enforce_joint_limits = declare_parameter<bool>(
      "solver.enforce_joint_limits", config.controller.enforce_joint_limits);
    config.controller.enforce_velocity_limits = declare_parameter<bool>(
      "solver.enforce_velocity_limits", config.controller.enforce_velocity_limits);
    config.controller.foot_position_weight = declareNumericParameter(
      "solver.weights.foot_position", config.controller.foot_position_weight);
    config.controller.flat_orientation_weight = declareNumericParameter(
      "solver.weights.flat_orientation", config.controller.flat_orientation_weight);
    config.controller.regularization_weight = declareNumericParameter(
      "solver.weights.regularization", config.controller.regularization_weight);

    config.controller.base_height_increment = declareNumericParameter(
      "commands.base_height_increment", config.controller.base_height_increment);
    config.controller.foot_spacing_increment = declareNumericParameter(
      "commands.foot_spacing_increment", config.controller.foot_spacing_increment);
    config.controller.min_base_height = declareNumericParameter(
      "commands.min_base_height", config.controller.min_base_height);
    config.controller.max_base_height = declareNumericParameter(
      "commands.max_base_height", config.controller.max_base_height);
    config.controller.min_foot_spacing = declareNumericParameter(
      "commands.min_foot_spacing", config.controller.min_foot_spacing);
    config.controller.max_foot_spacing = declareNumericParameter(
      "commands.max_foot_spacing", config.controller.max_foot_spacing);
    config.controller.button_debounce_s = declareNumericParameter(
      "commands.button_debounce_s", config.controller.button_debounce_s);

    config.controller.foot_polygon_x_min = declareNumericParameter(
      "support_polygon.foot_x_min", config.controller.foot_polygon_x_min);
    config.controller.foot_polygon_x_max = declareNumericParameter(
      "support_polygon.foot_x_max", config.controller.foot_polygon_x_max);
    config.controller.foot_polygon_y_half_width = declareNumericParameter(
      "support_polygon.foot_y_half_width", config.controller.foot_polygon_y_half_width);
    config.controller.com_margin = declareNumericParameter(
      "support_polygon.com_margin", config.controller.com_margin);

    if (config.publish_rate_hz <= 0.0 || config.joint_state_timeout_s <= 0.0) {
      throw std::runtime_error("publish_rate_hz and input.joint_state_timeout_s must be positive");
    }
    if (config.initial_joint_positions.size() != config.controller.joint_names.size()) {
      throw std::runtime_error("robot.initial_joint_positions must match robot.joint_names size");
    }
    for (const auto & joint : config.controller.joint_names) {
      if (std::find(config.output_joint_names.begin(), config.output_joint_names.end(), joint) ==
        config.output_joint_names.end())
      {
        throw std::runtime_error("robot.output_joint_names must contain every robot.joint_names entry");
      }
    }
    return config;
  }

  double declareNumericParameter(const std::string & name, double default_value)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.dynamic_typing = true;
    return numericParameterValue(
      name, declare_parameter(name, rclcpp::ParameterValue(default_value), descriptor));
  }

  void handleJoy(const sensor_msgs::msg::Joy::SharedPtr msg)
  {
    PicoPostureButtons buttons;
    if (msg->buttons.size() > 0) {
      buttons.a = msg->buttons[0] != 0;
    }
    if (msg->buttons.size() > 1) {
      buttons.b = msg->buttons[1] != 0;
    }
    if (msg->buttons.size() > 2) {
      buttons.x = msg->buttons[2] != 0;
    }
    if (msg->buttons.size() > 3) {
      buttons.y = msg->buttons[3] != 0;
    }

    bool should_log = false;
    {
      std::lock_guard<std::mutex> lock(input_mutex_);
      latest_buttons_ = buttons;
      should_log = !have_logged_buttons_ || !sameButtons(buttons, last_logged_buttons_);
      if (should_log) {
        last_logged_buttons_ = buttons;
        have_logged_buttons_ = true;
      }
    }

    if (should_log) {
      RCLCPP_INFO(
        get_logger(),
        "received pico buttons: A=%d B=%d X=%d Y=%d raw_count=%zu",
        buttons.a ? 1 : 0, buttons.b ? 1 : 0, buttons.x ? 1 : 0, buttons.y ? 1 : 0,
        msg->buttons.size());
    }
  }

  void handleJointState(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    std::unordered_map<std::string, double> values;
    for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
      values[msg->name[i]] = msg->position[i];
    }

    std::lock_guard<std::mutex> lock(input_mutex_);
    for (size_t i = 0; i < config_.controller.joint_names.size(); ++i) {
      const auto it = values.find(config_.controller.joint_names[i]);
      if (it != values.end()) {
        latest_joint_positions_[i] = it->second;
      }
    }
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
    LowerPostureInput input;
    input.base_pose = currentBasePose();
    input.left_foot_pose = currentFootPose(config_.controller.left_foot_frame);
    input.right_foot_pose = currentFootPose(config_.controller.right_foot_frame);
    input.time = now().seconds();
    {
      std::lock_guard<std::mutex> lock(input_mutex_);
      input.buttons = latest_buttons_;
      input.joint_positions = latest_joint_positions_;
    }

    const auto output = controller_->compute(input);
    publishOutput(output);
  }

  Eigen::Affine3d currentBasePose()
  {
    Eigen::Affine3d fallback = Eigen::Affine3d::Identity();
    fallback.translation().z() = config_.initial_base_height;
    if (!last_output_.joint_positions.empty()) {
      fallback = last_output_.base_target;
    }
    if (!config_.use_tf_poses) {
      return fallback;
    }

    try {
      return transformMsgToEigen(tf_buffer_.lookupTransform(
        config_.world_frame, config_.controller.base_frame, tf2::TimePointZero));
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Waiting for base TF %s -> %s; using fallback: %s",
        config_.world_frame.c_str(), config_.controller.base_frame.c_str(), e.what());
      return fallback;
    }
  }

  Eigen::Affine3d currentFootPose(const std::string & frame)
  {
    if (!last_output_.joint_positions.empty()) {
      if (frame == config_.controller.left_foot_frame) {
        return last_output_.left_foot_target;
      }
      return last_output_.right_foot_target;
    }
    if (!config_.use_tf_poses) {
      return Eigen::Affine3d::Identity();
    }

    try {
      return transformMsgToEigen(tf_buffer_.lookupTransform(
        config_.world_frame, frame, tf2::TimePointZero));
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Waiting for foot TF %s -> %s; using model default: %s",
        config_.world_frame.c_str(), frame.c_str(), e.what());
      return Eigen::Affine3d::Identity();
    }
  }

  void publishOutput(const LowerPostureOutput & output)
  {
    const auto stamp = now();
    last_output_ = output;

    sensor_msgs::msg::JointState joint_state;
    joint_state.header.stamp = stamp;
    {
      std::lock_guard<std::mutex> lock(input_mutex_);
      syncOutputJointState(
        config_.controller.joint_names, output.joint_positions, output.joint_velocities);
      joint_state.name = config_.output_joint_names;
      joint_state.position = output_joint_positions_;
      joint_state.velocity = output_joint_velocities_;
    }
    joint_state_pub_->publish(joint_state);
    selfIntegrateIfNeeded(output);

    std_msgs::msg::String status;
    status.data = std::string(lower_posture_controller::toString(output.status)) +
      ": " + output.status_message;
    status_pub_->publish(status);

    publishPose(base_target_pub_, stamp, config_.world_frame, output.base_target);
    if (config_.publish_base_tf) {
      tf_broadcaster_->sendTransform(eigenToTransformMsg(
        stamp, config_.world_frame, config_.controller.base_frame, output.base_target));
    }
    publishPose(left_foot_target_pub_, stamp, config_.world_frame, output.left_foot_target);
    publishPose(right_foot_target_pub_, stamp, config_.world_frame, output.right_foot_target);

    geometry_msgs::msg::PointStamped com;
    com.header.stamp = stamp;
    com.header.frame_id = config_.world_frame;
    com.point.x = output.com_world.x();
    com.point.y = output.com_world.y();
    com.point.z = output.com_world.z();
    com_pub_->publish(com);

    geometry_msgs::msg::PolygonStamped polygon;
    polygon.header.stamp = stamp;
    polygon.header.frame_id = config_.world_frame;
    for (const auto & point : output.support_polygon) {
      geometry_msgs::msg::Point32 p;
      p.x = static_cast<float>(point.x());
      p.y = static_cast<float>(point.y());
      p.z = 0.0f;
      polygon.polygon.points.push_back(p);
    }
    polygon_pub_->publish(polygon);

    publishProjection(output, stamp);
  }

  void publishProjection(const LowerPostureOutput & output, const rclcpp::Time & stamp)
  {
    if (!config_.publish_projection || !projection_pub_) {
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
    lines.color.r = 0.0f;
    lines.color.g = 0.75f;
    lines.color.b = 1.0f;
    lines.color.a = 0.95f;
    lines.lifetime = rclcpp::Duration::from_seconds(0.25);
    for (const auto & segment : output.projection_segments_world) {
      lines.points.push_back(projectedPointMsg(segment.first, config_.projection_z));
      lines.points.push_back(projectedPointMsg(segment.second, config_.projection_z));
    }

    visualization_msgs::msg::Marker points;
    points.header.stamp = stamp;
    points.header.frame_id = config_.world_frame;
    points.ns = "g1_xy_projection";
    points.id = 1;
    points.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    points.action = visualization_msgs::msg::Marker::ADD;
    points.pose.orientation.w = 1.0;
    points.scale.x = 0.035;
    points.scale.y = 0.035;
    points.scale.z = 0.035;
    points.color.r = 1.0f;
    points.color.g = 0.82f;
    points.color.b = 0.1f;
    points.color.a = 0.95f;
    points.lifetime = rclcpp::Duration::from_seconds(0.25);
    points.points.reserve(output.projection_points_world.size());
    for (const auto & point : output.projection_points_world) {
      points.points.push_back(projectedPointMsg(point, config_.projection_z));
    }

    visualization_msgs::msg::Marker com;
    com.header.stamp = stamp;
    com.header.frame_id = config_.world_frame;
    com.ns = "g1_xy_projection";
    com.id = 2;
    com.type = visualization_msgs::msg::Marker::SPHERE;
    com.action = visualization_msgs::msg::Marker::ADD;
    com.pose.position = projectedPointMsg(output.com_world, config_.projection_z);
    com.pose.orientation.w = 1.0;
    com.scale.x = 0.055;
    com.scale.y = 0.055;
    com.scale.z = 0.055;
    com.color.r = 1.0f;
    com.color.g = 0.15f;
    com.color.b = 0.05f;
    com.color.a = 0.95f;
    com.lifetime = rclcpp::Duration::from_seconds(0.25);

    markers.markers.push_back(std::move(lines));
    markers.markers.push_back(std::move(points));
    markers.markers.push_back(std::move(com));
    projection_pub_->publish(markers);
  }

  void selfIntegrateIfNeeded(const LowerPostureOutput & output)
  {
    if (!config_.self_integrate_when_no_joint_state || output.joint_positions.empty()) {
      return;
    }
    if (received_joint_state_ &&
      (now() - last_joint_state_time_).seconds() <= config_.joint_state_timeout_s)
    {
      return;
    }

    std::lock_guard<std::mutex> lock(input_mutex_);
    latest_joint_positions_ = output.joint_positions;
  }

  void syncOutputJointState(
    const std::vector<std::string> & names,
    const std::vector<double> & positions,
    const std::vector<double> & velocities)
  {
    if (output_joint_positions_.size() != config_.output_joint_names.size()) {
      output_joint_positions_.assign(config_.output_joint_names.size(), 0.0);
    }
    if (output_joint_velocities_.size() != config_.output_joint_names.size()) {
      output_joint_velocities_.assign(config_.output_joint_names.size(), 0.0);
    }

    for (size_t source_index = 0; source_index < names.size(); ++source_index) {
      const auto it = std::find(
        config_.output_joint_names.begin(), config_.output_joint_names.end(), names[source_index]);
      if (it == config_.output_joint_names.end()) {
        continue;
      }
      const auto output_index = static_cast<size_t>(
        std::distance(config_.output_joint_names.begin(), it));
      if (source_index < positions.size()) {
        output_joint_positions_[output_index] = positions[source_index];
      }
      output_joint_velocities_[output_index] =
        source_index < velocities.size() ? velocities[source_index] : 0.0;
    }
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

  NodeConfig config_;
  std::unique_ptr<LowerPostureController> controller_;
  std::mutex input_mutex_;
  PicoPostureButtons latest_buttons_;
  PicoPostureButtons last_logged_buttons_;
  std::vector<double> latest_joint_positions_;
  std::vector<double> output_joint_positions_;
  std::vector<double> output_joint_velocities_;
  bool received_joint_state_ = false;
  bool have_logged_buttons_ = false;
  rclcpp::Time last_joint_state_time_{0, 0, RCL_ROS_TIME};
  LowerPostureOutput last_output_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr base_target_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr left_foot_target_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr right_foot_target_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr com_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr polygon_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr projection_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<LowerPostureControllerNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("lower_posture_controller"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
