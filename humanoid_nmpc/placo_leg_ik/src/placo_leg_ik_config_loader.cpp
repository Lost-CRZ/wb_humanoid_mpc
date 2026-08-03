#include "placo_leg_ik/placo_leg_ik_config_loader.hpp"

#include <stdexcept>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>

namespace placo_leg_ik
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

PlacoLegIkConfigLoader::PlacoLegIkConfigLoader(rclcpp::Node & node)
: node_(node)
{
}

PlacoLegIkNodeParams PlacoLegIkConfigLoader::load()
{
  PlacoLegIkNodeParams params;
  params.side = node_.declare_parameter<std::string>("robot.side", "left");
  const auto g1_share = ament_index_cpp::get_package_share_directory("g1_description");
  const auto default_urdf = g1_share + "/urdf/g1_" + params.side + "_leg.urdf";

  params.base_frame = node_.declare_parameter<std::string>("robot.base_frame", "pelvis");
  params.solver.urdf_path = node_.declare_parameter<std::string>("robot.urdf_path", "");
  params.solver.ee_frame =
    node_.declare_parameter<std::string>("robot.ee_frame", params.side + "_ankle_roll_link");
  params.solver.contact_frame =
    node_.declare_parameter<std::string>("robot.contact_frame", params.solver.ee_frame);
  params.solver.knee_frame =
    node_.declare_parameter<std::string>("robot.knee_frame", params.side + "_knee_link");
  params.marker_name =
    node_.declare_parameter<std::string>("interactive_marker.name", "placo_leg_ik_target");
  params.marker_server_namespace =
    node_.declare_parameter<std::string>("interactive_marker.server_namespace", "placo_leg_ik_marker");
  params.marker_scale = declareNumericParameter("interactive_marker.scale", 0.28);
  params.target_source = node_.declare_parameter<std::string>("target.source", "interactive_marker");
  params.tf_target_frame =
    node_.declare_parameter<std::string>("target.tf_frame", "g1_" + params.side + "_foot_target");
  params.lock_target_z = node_.declare_parameter<bool>("target.lock_z", true);
  (void)node_.declare_parameter<bool>("target.lock_roll_pitch", true);
  params.lock_target_roll_pitch = true;
  params.solver.use_knee_task = node_.declare_parameter<bool>("target.use_knee", false);
  params.solver.anchor_contact_frame =
    node_.declare_parameter<bool>("target.anchor_contact_frame", false);
  params.tf_knee_target_frame =
    node_.declare_parameter<std::string>("target.knee_tf_frame", "g1_" + params.side + "_knee_target");
  params.publish_rate = declareNumericParameter("solver.publish_rate");
  params.solver.hz = declareNumericParameter("solver.hz");
  params.solver.joint_velocity_limit = declareNumericParameter("solver.joint_velocity_limit");
  params.solver.enforce_velocity_limits =
    node_.declare_parameter<bool>("solver.enforce_velocity_limits", false);
  params.solver.position_weight = declareNumericParameter("solver.weights.position");
  params.solver.orientation_weight = declareNumericParameter("solver.weights.orientation");
  params.solver.knee_position_weight = declareNumericParameter("solver.weights.knee_position", 0.0);
  params.solver.regularization_weight = declareNumericParameter("solver.weights.regularization");
  params.solver.position_deadband = declareNumericParameter("solver.deadband.position", 0.0);
  params.solver.orientation_deadband = declareNumericParameter("solver.deadband.orientation", 0.0);
  params.solver.knee_position_deadband =
    declareNumericParameter("solver.deadband.knee_position", 0.0);
  params.acceptance_max_position_error =
    declareNumericParameter("solver.acceptance.max_position_error", params.acceptance_max_position_error);
  params.acceptance_max_orientation_error =
    declareNumericParameter("solver.acceptance.max_orientation_error", params.acceptance_max_orientation_error);
  params.acceptance_max_position_error_increase = declareNumericParameter(
    "solver.acceptance.max_position_error_increase", params.acceptance_max_position_error_increase);
  params.acceptance_max_orientation_error_increase = declareNumericParameter(
    "solver.acceptance.max_orientation_error_increase", params.acceptance_max_orientation_error_increase);
  params.acceptance_max_joint_delta =
    declareNumericParameter("solver.acceptance.max_joint_delta", params.acceptance_max_joint_delta);

  if (params.solver.urdf_path.empty()) {
    params.solver.urdf_path = default_urdf;
  }
  params.solver.joint_names = legJointNames(params.side);

  validate(params);
  return params;
}

double PlacoLegIkConfigLoader::declareNumericParameter(const std::string & name)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.dynamic_typing = true;
  return numericParameterValue(
    name, node_.declare_parameter(name, rclcpp::ParameterValue{}, descriptor));
}

double PlacoLegIkConfigLoader::declareNumericParameter(const std::string & name, double default_value)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.dynamic_typing = true;
  return numericParameterValue(
    name, node_.declare_parameter(name, rclcpp::ParameterValue(default_value), descriptor));
}

void PlacoLegIkConfigLoader::validate(const PlacoLegIkNodeParams & params) const
{
  if (params.side != "left" && params.side != "right") {
    throw std::runtime_error("robot.side must be 'left' or 'right'");
  }
  if (params.base_frame.empty() || params.marker_name.empty() ||
    params.marker_server_namespace.empty())
  {
    throw std::runtime_error("robot.base_frame and interactive marker names must not be empty");
  }
  if (params.target_source != "interactive_marker" && params.target_source != "tf") {
    throw std::runtime_error("target.source must be 'interactive_marker' or 'tf'");
  }
  if (params.target_source == "tf" && params.tf_target_frame.empty()) {
    throw std::runtime_error("target.tf_frame must not be empty when target.source is 'tf'");
  }
  if (params.solver.use_knee_task && params.target_source != "tf") {
    throw std::runtime_error("target.use_knee is only supported when target.source is 'tf'");
  }
  if (params.solver.use_knee_task && params.tf_knee_target_frame.empty()) {
    throw std::runtime_error("target.knee_tf_frame must not be empty when target.use_knee is true");
  }
  if (params.publish_rate <= 0.0 || params.marker_scale <= 0.0) {
    throw std::runtime_error("solver.publish_rate and interactive_marker.scale must be positive");
  }
  if (params.acceptance_max_position_error < 0.0 ||
    params.acceptance_max_orientation_error < 0.0 ||
    params.acceptance_max_position_error_increase < 0.0 ||
    params.acceptance_max_orientation_error_increase < 0.0 ||
    params.acceptance_max_joint_delta < 0.0)
  {
    throw std::runtime_error("solver.acceptance thresholds must be non-negative");
  }
}

}  // namespace placo_leg_ik
