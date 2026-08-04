#include "full_ik_solver/config/full_ik_config_loader.hpp"

#include <stdexcept>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>

namespace full_ik_solver
{
namespace
{

// ============================================================================
// Parameter Name And Default Helpers
//
// Keep legacy YAML names stable while writing into side-indexed C++ config.
// ============================================================================

std::string robotSideParameter(Side side, const std::string & suffix)
{
  return "robot." + sideName(side) + "_" + suffix;
}

std::string frameSideParameter(Side side, const std::string & suffix)
{
  return "frames." + sideName(side) + "_" + suffix;
}

std::string defaultSideUrdf(
  const std::string & g1_share,
  Side side,
  Limb limb)
{
  return g1_share + "/urdf/g1_" + sideName(side) + "_" +
         (limb == Limb::Arm ? "arm" : "leg") + ".urdf";
}

std::vector<std::string> defaultArmJointNames(Side side)
{
  return side == Side::Left ? leftArmJointNames() : rightArmJointNames();
}

std::vector<std::string> defaultLegJointNames(Side side)
{
  return side == Side::Left ? leftLegJointNames() : rightLegJointNames();
}

std::string defaultFootFrame(Side side)
{
  return side == Side::Left ? "left_ankle_roll_link" : "right_ankle_roll_link";
}

std::string defaultHandFrame(Side side)
{
  return side == Side::Left ? "left_wrist_yaw_link" : "right_wrist_yaw_link";
}

std::string defaultElbowFrame(Side side)
{
  return side == Side::Left ? "left_elbow_link" : "right_elbow_link";
}

std::string defaultKneeFrame(Side side)
{
  return side == Side::Left ? "left_knee_link" : "right_knee_link";
}

std::string defaultHandTargetFrame(Side side)
{
  return side == Side::Left ? "g1_left_hand_target" : "g1_right_hand_target";
}

std::string defaultElbowTargetFrame(Side side)
{
  return side == Side::Left ? "g1_left_elbow_target" : "g1_right_elbow_target";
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

}  // namespace

// ============================================================================
// Loader Lifecycle
// ============================================================================

FullIkConfigLoader::FullIkConfigLoader(rclcpp::Node & node)
: node_(node)
{
}

FullIkConfig FullIkConfigLoader::load()
{
  FullIkConfig config;
  const std::string g1_share = ament_index_cpp::get_package_share_directory("g1_description");

  // Robot identity, side-specific frames, and joint vectors.
  config.full_urdf_path = node_.declare_parameter<std::string>(
    "robot.full_urdf_path", g1_share + "/urdf/g1_29dof.urdf");
  if (config.full_urdf_path.empty()) {
    config.full_urdf_path = g1_share + "/urdf/g1_29dof.urdf";
  }

  config.base_frame = node_.declare_parameter<std::string>("robot.base_frame", config.base_frame);
  config.torso_frame = node_.declare_parameter<std::string>("robot.torso_frame", config.torso_frame);

  for (const Side side : allSides()) {
    PlacoArmIkSolverParams & arm = config.armParams(side);
    PlacoLegIkSolverParams & leg = config.legParams(side);

    arm.urdf_path = node_.declare_parameter<std::string>(
      robotSideParameter(side, "arm_urdf_path"), defaultSideUrdf(g1_share, side, Limb::Arm));
    leg.urdf_path = node_.declare_parameter<std::string>(
      robotSideParameter(side, "leg_urdf_path"), defaultSideUrdf(g1_share, side, Limb::Leg));
    if (arm.urdf_path.empty()) arm.urdf_path = defaultSideUrdf(g1_share, side, Limb::Arm);
    if (leg.urdf_path.empty()) leg.urdf_path = defaultSideUrdf(g1_share, side, Limb::Leg);

    const std::string foot_frame = node_.declare_parameter<std::string>(
      robotSideParameter(side, "foot_frame"), defaultFootFrame(side));
    leg.ee_frame = foot_frame;
    leg.contact_frame = foot_frame;
    leg.knee_frame = node_.declare_parameter<std::string>(
      robotSideParameter(side, "knee_frame"), defaultKneeFrame(side));
    arm.ee_frame = node_.declare_parameter<std::string>(
      robotSideParameter(side, "hand_frame"), defaultHandFrame(side));
    arm.elbow_frame = node_.declare_parameter<std::string>(
      robotSideParameter(side, "elbow_frame"), defaultElbowFrame(side));

    leg.joint_names = node_.declare_parameter<std::vector<std::string>>(
      robotSideParameter(side, "leg_joint_names"), defaultLegJointNames(side));
    arm.joint_names = node_.declare_parameter<std::vector<std::string>>(
      robotSideParameter(side, "arm_joint_names"), defaultArmJointNames(side));

    config.initialLegPositions(side) = node_.declare_parameter<std::vector<double>>(
      robotSideParameter(side, "initial_leg_positions"),
      std::vector<double>{-0.2, 0.0, 0.0, 0.4, -0.2, 0.0});

    config.handTargetFrame(side) = node_.declare_parameter<std::string>(
      frameSideParameter(side, "hand_target"), defaultHandTargetFrame(side));
    config.elbowTargetFrame(side) = node_.declare_parameter<std::string>(
      frameSideParameter(side, "elbow_target"), defaultElbowTargetFrame(side));
  }

  config.output_joint_names = node_.declare_parameter<std::vector<std::string>>(
    "robot.output_joint_names", g1ActuatedJointNames());

  // ROS topics, world/target frames, and node timing.
  config.joy_topic = node_.declare_parameter<std::string>("topics.joy", config.joy_topic);
  config.joint_state_topic = node_.declare_parameter<std::string>(
    "topics.joint_state", config.joint_state_topic);
  config.output_joint_state_topic = node_.declare_parameter<std::string>(
    "topics.output_joint_state", config.output_joint_state_topic);
  config.world_frame = node_.declare_parameter<std::string>("frames.world", config.world_frame);
  config.use_anchor_relative_targets = node_.declare_parameter<bool>(
    "pico_target.use_anchor_relative_targets", config.use_anchor_relative_targets);
  config.target_anchor_frame = node_.declare_parameter<std::string>(
    "pico_target.anchor_frame", config.target_anchor_frame);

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

  // Button-driven posture command limits and stance tolerances.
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

  // CoM/support-polygon filtering and visualization settings.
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

  // Shared arm IK solver parameters copied into each side's arm config.
  const double arm_hz = declareNumericParameter("arm_solver.hz", 500.0);
  const double arm_joint_velocity_limit = declareNumericParameter("arm_solver.joint_velocity_limit", 3.0);
  const bool arm_use_elbow_task = node_.declare_parameter<bool>("arm_solver.use_elbow_targets", false);
  const double arm_position_weight = declareNumericParameter("arm_solver.weights.position", 2.0);
  const double arm_orientation_weight = declareNumericParameter("arm_solver.weights.orientation", 0.06);
  const double arm_elbow_position_weight = declareNumericParameter("arm_solver.weights.elbow_position", 0.25);
  const double arm_regularization_weight = declareNumericParameter("arm_solver.weights.regularization", 0.0001);
  const double arm_position_deadband = declareNumericParameter("arm_solver.deadband.position", 0.01);
  const double arm_orientation_deadband = declareNumericParameter("arm_solver.deadband.orientation", 0.01);
  const double arm_elbow_position_deadband = declareNumericParameter(
    "arm_solver.deadband.elbow_position", 0.015);
  for (const Side side : allSides()) {
    PlacoArmIkSolverParams & arm = config.armParams(side);
    arm.hz = arm_hz;
    arm.joint_velocity_limit = arm_joint_velocity_limit;
    arm.use_elbow_task = arm_use_elbow_task;
    arm.position_weight = arm_position_weight;
    arm.orientation_weight = arm_orientation_weight;
    arm.elbow_position_weight = arm_elbow_position_weight;
    arm.regularization_weight = arm_regularization_weight;
    arm.position_deadband = arm_position_deadband;
    arm.orientation_deadband = arm_orientation_deadband;
    arm.elbow_position_deadband = arm_elbow_position_deadband;
  }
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

  // Shared leg IK solver parameters copied into each side's leg config.
  const double leg_hz = declareNumericParameter("leg_solver.hz", 500.0);
  const double leg_joint_velocity_limit = declareNumericParameter("leg_solver.joint_velocity_limit", 3.0);
  const bool leg_enforce_velocity_limits =
    node_.declare_parameter<bool>("leg_solver.enforce_velocity_limits", false);
  config.leg_steps_per_tick = static_cast<int>(declareNumericParameter("leg_solver.steps_per_tick", 4));
  const bool leg_use_knee_task = node_.declare_parameter<bool>("leg_solver.use_knee_targets", false);
  const double leg_position_weight = declareNumericParameter("leg_solver.weights.position", 2.0);
  const double leg_orientation_weight = declareNumericParameter("leg_solver.weights.orientation", 0.08);
  const double leg_knee_position_weight = declareNumericParameter("leg_solver.weights.knee_position", 0.25);
  const double leg_regularization_weight = declareNumericParameter("leg_solver.weights.regularization", 0.0001);
  const double leg_position_deadband = declareNumericParameter("leg_solver.deadband.position", 0.005);
  const double leg_orientation_deadband = declareNumericParameter("leg_solver.deadband.orientation", 0.01);
  const double leg_knee_position_deadband = declareNumericParameter("leg_solver.deadband.knee_position", 0.015);
  for (const Side side : allSides()) {
    PlacoLegIkSolverParams & leg = config.legParams(side);
    leg.hz = leg_hz;
    leg.joint_velocity_limit = leg_joint_velocity_limit;
    leg.enforce_velocity_limits = leg_enforce_velocity_limits;
    leg.use_knee_task = leg_use_knee_task;
    leg.position_weight = leg_position_weight;
    leg.orientation_weight = leg_orientation_weight;
    leg.knee_position_weight = leg_knee_position_weight;
    leg.regularization_weight = leg_regularization_weight;
    leg.position_deadband = leg_position_deadband;
    leg.orientation_deadband = leg_orientation_deadband;
    leg.knee_position_deadband = leg_knee_position_deadband;
  }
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
  for (const Side side : allSides()) {
    if (config.initialLegPositions(side).size() !=
      config.legParams(side).joint_names.size())
    {
      throw std::runtime_error(
        sideName(side) + " initial leg position vector size must match configured leg joint names");
    }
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
