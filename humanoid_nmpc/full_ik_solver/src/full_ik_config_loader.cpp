#include "full_ik_solver/full_ik_config_loader.hpp"

#include <stdexcept>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>

namespace full_ik_solver
{
namespace
{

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

}  // namespace

FullIkConfigLoader::FullIkConfigLoader(rclcpp::Node & node)
: node_(node)
{
}

FullIkConfig FullIkConfigLoader::load()
{
  FullIkConfig config;
  const auto g1_share = ament_index_cpp::get_package_share_directory("g1_description");
  config.full_urdf_path = node_.declare_parameter<std::string>(
    "robot.full_urdf_path", g1_share + "/urdf/g1_29dof.urdf");
  if (config.full_urdf_path.empty()) {
    config.full_urdf_path = g1_share + "/urdf/g1_29dof.urdf";
  }

  auto left_arm_urdf = node_.declare_parameter<std::string>(
    "robot.left_arm_urdf_path", g1_share + "/urdf/g1_left_arm.urdf");
  auto right_arm_urdf = node_.declare_parameter<std::string>(
    "robot.right_arm_urdf_path", g1_share + "/urdf/g1_right_arm.urdf");
  auto left_leg_urdf = node_.declare_parameter<std::string>(
    "robot.left_leg_urdf_path", g1_share + "/urdf/g1_left_leg.urdf");
  auto right_leg_urdf = node_.declare_parameter<std::string>(
    "robot.right_leg_urdf_path", g1_share + "/urdf/g1_right_leg.urdf");
  if (left_arm_urdf.empty()) left_arm_urdf = g1_share + "/urdf/g1_left_arm.urdf";
  if (right_arm_urdf.empty()) right_arm_urdf = g1_share + "/urdf/g1_right_arm.urdf";
  if (left_leg_urdf.empty()) left_leg_urdf = g1_share + "/urdf/g1_left_leg.urdf";
  if (right_leg_urdf.empty()) right_leg_urdf = g1_share + "/urdf/g1_right_leg.urdf";

  config.base_frame = node_.declare_parameter<std::string>("robot.base_frame", config.base_frame);
  config.torso_frame = node_.declare_parameter<std::string>("robot.torso_frame", config.torso_frame);
  const auto left_foot_frame = node_.declare_parameter<std::string>(
    "robot.left_foot_frame", "left_ankle_roll_link");
  const auto right_foot_frame = node_.declare_parameter<std::string>(
    "robot.right_foot_frame", "right_ankle_roll_link");
  const auto left_knee_frame = node_.declare_parameter<std::string>(
    "robot.left_knee_frame", "left_knee_link");
  const auto right_knee_frame = node_.declare_parameter<std::string>(
    "robot.right_knee_frame", "right_knee_link");

  config.left_leg.joint_names = node_.declare_parameter<std::vector<std::string>>(
    "robot.left_leg_joint_names", leftLegJointNames());
  config.right_leg.joint_names = node_.declare_parameter<std::vector<std::string>>(
    "robot.right_leg_joint_names", rightLegJointNames());
  config.left_arm.joint_names = node_.declare_parameter<std::vector<std::string>>(
    "robot.left_arm_joint_names", leftArmJointNames());
  config.right_arm.joint_names = node_.declare_parameter<std::vector<std::string>>(
    "robot.right_arm_joint_names", rightArmJointNames());
  config.output_joint_names = node_.declare_parameter<std::vector<std::string>>(
    "robot.output_joint_names", g1ActuatedJointNames());

  const std::vector<double> default_left_leg{-0.2, 0.0, 0.0, 0.4, -0.2, 0.0};
  const std::vector<double> default_right_leg{-0.2, 0.0, 0.0, 0.4, -0.2, 0.0};
  config.initial_left_leg_positions = node_.declare_parameter<std::vector<double>>(
    "robot.initial_left_leg_positions", default_left_leg);
  config.initial_right_leg_positions = node_.declare_parameter<std::vector<double>>(
    "robot.initial_right_leg_positions", default_right_leg);

  config.joy_topic = node_.declare_parameter<std::string>("topics.joy", config.joy_topic);
  config.joint_state_topic = node_.declare_parameter<std::string>(
    "topics.joint_state", config.joint_state_topic);
  config.output_joint_state_topic = node_.declare_parameter<std::string>(
    "topics.output_joint_state", config.output_joint_state_topic);
  config.world_frame = node_.declare_parameter<std::string>("frames.world", config.world_frame);
  config.left_hand_target_frame = node_.declare_parameter<std::string>(
    "frames.left_hand_target", config.left_hand_target_frame);
  config.right_hand_target_frame = node_.declare_parameter<std::string>(
    "frames.right_hand_target", config.right_hand_target_frame);
  config.left_elbow_target_frame = node_.declare_parameter<std::string>(
    "frames.left_elbow_target", config.left_elbow_target_frame);
  config.right_elbow_target_frame = node_.declare_parameter<std::string>(
    "frames.right_elbow_target", config.right_elbow_target_frame);

  config.self_integrate_when_no_joint_state = node_.declare_parameter<bool>(
    "input.self_integrate_when_no_joint_state", config.self_integrate_when_no_joint_state);
  config.joint_state_timeout_s = declareNumericParameter(
    "input.joint_state_timeout_s", config.joint_state_timeout_s);
  config.target_timeout_s = declareNumericParameter("input.target_timeout_s", config.target_timeout_s);
  config.publish_base_tf = node_.declare_parameter<bool>("output.publish_base_tf", config.publish_base_tf);
  config.publish_com_projection = node_.declare_parameter<bool>(
    "output.publish_com_projection", config.publish_com_projection);
  config.projection_z = declareNumericParameter("output.projection_z", config.projection_z);
  config.publish_rate_hz = declareNumericParameter("publish_rate_hz", config.publish_rate_hz);
  config.solver_thread_hz = declareNumericParameter("solver_thread_hz", config.solver_thread_hz);
  config.initial_base_height = declareNumericParameter("initial_base_height", config.initial_base_height);

  config.posture.base_height_increment = declareNumericParameter(
    "posture_commands.base_height_increment", config.posture.base_height_increment);
  config.posture.foot_spacing_increment = declareNumericParameter(
    "posture_commands.foot_spacing_increment", config.posture.foot_spacing_increment);
  config.posture.min_base_height = declareNumericParameter(
    "posture_commands.min_base_height", config.posture.min_base_height);
  config.posture.max_base_height = declareNumericParameter(
    "posture_commands.max_base_height", config.posture.max_base_height);
  config.posture.min_foot_spacing = declareNumericParameter(
    "posture_commands.min_foot_spacing", config.posture.min_foot_spacing);
  config.posture.max_foot_spacing = declareNumericParameter(
    "posture_commands.max_foot_spacing", config.posture.max_foot_spacing);
  config.posture.button_debounce_s = declareNumericParameter(
    "posture_commands.button_debounce_s", config.posture.button_debounce_s);
  config.posture.stance_xy_tolerance = declareNumericParameter(
    "posture_commands.stance_xy_tolerance", config.posture.stance_xy_tolerance);
  config.posture.stance_z_tolerance = declareNumericParameter(
    "posture_commands.stance_z_tolerance", config.posture.stance_z_tolerance);

  config.support.foot_x_min = declareNumericParameter(
    "support_polygon.foot_x_min", config.support.foot_x_min);
  config.support.foot_x_max = declareNumericParameter(
    "support_polygon.foot_x_max", config.support.foot_x_max);
  config.support.foot_y_half_width = declareNumericParameter(
    "support_polygon.foot_y_half_width", config.support.foot_y_half_width);
  config.support.com_margin = declareNumericParameter("support_polygon.com_margin", config.support.com_margin);
  config.scale_arm_update_when_outside = node_.declare_parameter<bool>(
    "support_polygon.scale_arm_update_when_outside", config.scale_arm_update_when_outside);
  config.hold_arm_update_when_outside = node_.declare_parameter<bool>(
    "support_polygon.hold_arm_update_when_outside", config.hold_arm_update_when_outside);
  config.support.filter_iterations = static_cast<int>(
    declareNumericParameter("support_polygon.filter_iterations", config.support.filter_iterations));

  config.left_arm.urdf_path = left_arm_urdf;
  config.right_arm.urdf_path = right_arm_urdf;
  config.left_arm.ee_frame = node_.declare_parameter<std::string>(
    "robot.left_hand_frame", "left_wrist_yaw_link");
  config.right_arm.ee_frame = node_.declare_parameter<std::string>(
    "robot.right_hand_frame", "right_wrist_yaw_link");
  config.left_arm.elbow_frame = node_.declare_parameter<std::string>(
    "robot.left_elbow_frame", "left_elbow_link");
  config.right_arm.elbow_frame = node_.declare_parameter<std::string>(
    "robot.right_elbow_frame", "right_elbow_link");
  config.left_arm.hz = declareNumericParameter("arm_solver.hz", 500.0);
  config.right_arm.hz = config.left_arm.hz;
  config.left_arm.joint_velocity_limit = declareNumericParameter("arm_solver.joint_velocity_limit", 3.0);
  config.right_arm.joint_velocity_limit = config.left_arm.joint_velocity_limit;
  config.left_arm.use_elbow_task = node_.declare_parameter<bool>("arm_solver.use_elbow_targets", false);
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
  config.left_arm.elbow_position_deadband = declareNumericParameter(
    "arm_solver.deadband.elbow_position", 0.015);
  config.right_arm.elbow_position_deadband = config.left_arm.elbow_position_deadband;
  config.arm_candidate_check.max_position_error = declareNumericParameter(
    "arm_solver.acceptance.max_position_error", config.arm_candidate_check.max_position_error);
  config.arm_candidate_check.max_orientation_error = declareNumericParameter(
    "arm_solver.acceptance.max_orientation_error", config.arm_candidate_check.max_orientation_error);
  config.arm_candidate_check.max_position_error_increase = declareNumericParameter(
    "arm_solver.acceptance.max_position_error_increase",
    config.arm_candidate_check.max_position_error_increase);
  config.arm_candidate_check.max_orientation_error_increase = declareNumericParameter(
    "arm_solver.acceptance.max_orientation_error_increase",
    config.arm_candidate_check.max_orientation_error_increase);
  config.arm_candidate_check.max_joint_delta = declareNumericParameter(
    "arm_solver.acceptance.max_joint_delta", config.arm_candidate_check.max_joint_delta);

  config.left_leg.urdf_path = left_leg_urdf;
  config.right_leg.urdf_path = right_leg_urdf;
  config.left_leg.ee_frame = left_foot_frame;
  config.right_leg.ee_frame = right_foot_frame;
  config.left_leg.contact_frame = left_foot_frame;
  config.right_leg.contact_frame = right_foot_frame;
  config.left_leg.knee_frame = left_knee_frame;
  config.right_leg.knee_frame = right_knee_frame;
  config.left_leg.hz = declareNumericParameter("leg_solver.hz", 500.0);
  config.right_leg.hz = config.left_leg.hz;
  config.left_leg.joint_velocity_limit = declareNumericParameter("leg_solver.joint_velocity_limit", 3.0);
  config.right_leg.joint_velocity_limit = config.left_leg.joint_velocity_limit;
  config.left_leg.enforce_velocity_limits =
    node_.declare_parameter<bool>("leg_solver.enforce_velocity_limits", false);
  config.right_leg.enforce_velocity_limits = config.left_leg.enforce_velocity_limits;
  config.leg_steps_per_tick = static_cast<int>(declareNumericParameter("leg_solver.steps_per_tick", 4));
  config.left_leg.use_knee_task = node_.declare_parameter<bool>("leg_solver.use_knee_targets", false);
  config.right_leg.use_knee_task = config.left_leg.use_knee_task;
  config.left_leg.position_weight = declareNumericParameter("leg_solver.weights.position", 2.0);
  config.right_leg.position_weight = config.left_leg.position_weight;
  config.left_leg.orientation_weight = declareNumericParameter("leg_solver.weights.orientation", 0.08);
  config.right_leg.orientation_weight = config.left_leg.orientation_weight;
  config.left_leg.knee_position_weight = declareNumericParameter("leg_solver.weights.knee_position", 0.25);
  config.right_leg.knee_position_weight = config.left_leg.knee_position_weight;
  config.left_leg.regularization_weight = declareNumericParameter("leg_solver.weights.regularization", 0.0001);
  config.right_leg.regularization_weight = config.left_leg.regularization_weight;
  config.left_leg.position_deadband = declareNumericParameter("leg_solver.deadband.position", 0.005);
  config.right_leg.position_deadband = config.left_leg.position_deadband;
  config.left_leg.orientation_deadband = declareNumericParameter("leg_solver.deadband.orientation", 0.01);
  config.right_leg.orientation_deadband = config.left_leg.orientation_deadband;
  config.left_leg.knee_position_deadband = declareNumericParameter("leg_solver.deadband.knee_position", 0.015);
  config.right_leg.knee_position_deadband = config.left_leg.knee_position_deadband;
  config.leg_candidate_check.max_position_error = declareNumericParameter(
    "leg_solver.acceptance.max_position_error", config.leg_candidate_check.max_position_error);
  config.leg_candidate_check.max_orientation_error = declareNumericParameter(
    "leg_solver.acceptance.max_orientation_error", config.leg_candidate_check.max_orientation_error);
  config.leg_candidate_check.max_position_error_increase = declareNumericParameter(
    "leg_solver.acceptance.max_position_error_increase",
    config.leg_candidate_check.max_position_error_increase);
  config.leg_candidate_check.max_orientation_error_increase = declareNumericParameter(
    "leg_solver.acceptance.max_orientation_error_increase",
    config.leg_candidate_check.max_orientation_error_increase);
  config.leg_candidate_check.max_joint_delta = declareNumericParameter(
    "leg_solver.acceptance.max_joint_delta", config.leg_candidate_check.max_joint_delta);

  validate(config);
  return config;
}

double FullIkConfigLoader::declareNumericParameter(const std::string & name, double default_value)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.dynamic_typing = true;
  return numericParameterValue(
    name, node_.declare_parameter(name, rclcpp::ParameterValue(default_value), descriptor));
}

void FullIkConfigLoader::validate(const FullIkConfig & config) const
{
  if (config.publish_rate_hz <= 0.0 || config.solver_thread_hz <= 0.0 ||
    config.leg_steps_per_tick <= 0 ||
    config.support.filter_iterations <= 0)
  {
    throw std::runtime_error(
      "publish_rate_hz, solver_thread_hz, solver steps, and support filter iterations must be valid");
  }
  if (config.initial_left_leg_positions.size() != config.left_leg.joint_names.size() ||
    config.initial_right_leg_positions.size() != config.right_leg.joint_names.size())
  {
    throw std::runtime_error("initial leg position vector sizes must match configured leg joint names");
  }
  if (config.posture.min_base_height > config.posture.max_base_height ||
    config.posture.min_foot_spacing > config.posture.max_foot_spacing)
  {
    throw std::runtime_error("posture command min values must not exceed max values");
  }
  if (config.posture.base_height_increment < 0.0 ||
    config.posture.foot_spacing_increment < 0.0 ||
    config.posture.button_debounce_s < 0.0 ||
    config.posture.stance_xy_tolerance < 0.0 ||
    config.posture.stance_z_tolerance < 0.0)
  {
    throw std::runtime_error("posture command increments, debounce, and stance tolerances must be non-negative");
  }
  if (config.arm_candidate_check.max_position_error < 0.0 ||
    config.arm_candidate_check.max_orientation_error < 0.0 ||
    config.arm_candidate_check.max_position_error_increase < 0.0 ||
    config.arm_candidate_check.max_orientation_error_increase < 0.0 ||
    config.arm_candidate_check.max_joint_delta < 0.0 ||
    config.leg_candidate_check.max_position_error < 0.0 ||
    config.leg_candidate_check.max_orientation_error < 0.0 ||
    config.leg_candidate_check.max_position_error_increase < 0.0 ||
    config.leg_candidate_check.max_orientation_error_increase < 0.0 ||
    config.leg_candidate_check.max_joint_delta < 0.0)
  {
    throw std::runtime_error("IK candidate acceptance thresholds must be non-negative");
  }
}

}  // namespace full_ik_solver
