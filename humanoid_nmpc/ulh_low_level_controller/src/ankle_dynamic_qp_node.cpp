#include "dynamic_qp/AnkleDynamicQPROS.h"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <yaml-cpp/yaml.h>

#include <Eigen/Core>

#include <filesystem>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

std::string packageFilePath(
  const std::string & package_name,
  const std::filesystem::path & relative_path)
{
  return (std::filesystem::path(ament_index_cpp::get_package_share_directory(package_name)) /
         relative_path)
    .string();
}

std::string readOption(
  const std::vector<std::string> & args,
  const std::string & option_name,
  const std::string & default_value)
{
  for (std::size_t i = 1; i + 1 < args.size(); ++i) {
    if (args[i] == option_name) {
      return args[i + 1];
    }
  }
  return default_value;
}

void validateReadableFile(const std::string & path, const std::string & label)
{
  if (path.empty()) {
    throw std::invalid_argument(label + " path must not be empty");
  }
  if (!std::filesystem::is_regular_file(path)) {
    throw std::runtime_error(label + " path is not a readable file: " + path);
  }
}

double readOptionalDouble(const YAML::Node & node, const std::string & key, const double fallback)
{
  return node && node[key] ? node[key].as<double>() : fallback;
}

int readOptionalInt(const YAML::Node & node, const std::string & key, const int fallback)
{
  return node && node[key] ? node[key].as<int>() : fallback;
}

Eigen::Vector3d readOptionalVector3(
  const YAML::Node & node,
  const std::string & key,
  const Eigen::Vector3d & fallback)
{
  if (!node || !node[key]) {
    return fallback;
  }
  const auto values = node[key];
  if (!values.IsSequence() || values.size() != 3) {
    throw std::runtime_error("AnkleDynamicsQP config key must be a 3D vector: " + key);
  }
  return Eigen::Vector3d(values[0].as<double>(), values[1].as<double>(), values[2].as<double>());
}

ulh_low_level_controller::AnkleDynamicsQP::Config loadAnkleDynamicsQPConfig(
  const std::string & path)
{
  validateReadableFile(path, "AnkleDynamicsQP controller YAML");
  const auto root = YAML::LoadFile(path);
  const auto config_node = root["ankle_dynamics_qp"];
  if (!config_node) {
    throw std::runtime_error("controller YAML must contain ankle_dynamics_qp section");
  }

  ulh_low_level_controller::AnkleDynamicsQP::Config config;
  config.control_rate_hz =
    readOptionalDouble(config_node, "control_rate", config.control_rate_hz);
  config.gravity = readOptionalDouble(config_node, "gravity", config.gravity);
  config.base_velocity_kv =
    readOptionalDouble(config_node, "base_velocity_kv", config.base_velocity_kv);
  config.base_velocity_tracking_weight = readOptionalDouble(
    config_node, "base_velocity_tracking_weight", config.base_velocity_tracking_weight);
  config.zero_roll_kp = readOptionalDouble(config_node, "zero_roll_kp", config.zero_roll_kp);
  config.zero_roll_kd = readOptionalDouble(config_node, "zero_roll_kd", config.zero_roll_kd);
  config.roll_moment_tracking_weight = readOptionalDouble(
    config_node, "roll_moment_tracking_weight", config.roll_moment_tracking_weight);
  config.force_regularization_weight = readOptionalDouble(
    config_node, "force_regularization_weight", config.force_regularization_weight);
  config.moment_regularization_weight = readOptionalDouble(
    config_node, "moment_regularization_weight", config.moment_regularization_weight);
  config.friction_mu = readOptionalDouble(config_node, "friction_mu", config.friction_mu);
  config.friction_cone_facets =
    readOptionalInt(config_node, "friction_cone_facets", config.friction_cone_facets);
  config.min_normal_force =
    readOptionalDouble(config_node, "min_normal_force", config.min_normal_force);
  config.max_normal_force =
    readOptionalDouble(config_node, "max_normal_force", config.max_normal_force);
  config.max_roll_moment =
    readOptionalDouble(config_node, "max_roll_moment", config.max_roll_moment);
  config.left_contact_to_load =
    readOptionalVector3(config_node, "left_contact_to_load", config.left_contact_to_load);
  config.right_contact_to_load =
    readOptionalVector3(config_node, "right_contact_to_load", config.right_contact_to_load);
  config.left_base_to_contact =
    readOptionalVector3(config_node, "left_base_to_contact", config.left_base_to_contact);
  config.right_base_to_contact =
    readOptionalVector3(config_node, "right_base_to_contact", config.right_base_to_contact);
  return config;
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    const auto non_ros_args = rclcpp::remove_ros_arguments(argc, argv);
    const auto default_g1_urdf_path =
      packageFilePath("g1_description", "g1_29dof.urdf");
    const auto default_ulh01_urdf_path =
      packageFilePath("ulh01", "urdf/ULH01.urdf");
    const auto default_controller_config_path =
      packageFilePath("ulh_low_level_controller", "config/controller.yaml");

    const auto g1_urdf_path =
      readOption(non_ros_args, "--g1-urdf-path", default_g1_urdf_path);
    const auto ulh01_urdf_path =
      readOption(non_ros_args, "--ulh01-urdf-path", default_ulh01_urdf_path);
    const auto controller_config_path =
      readOption(non_ros_args, "--controller-config-path", default_controller_config_path);

    validateReadableFile(g1_urdf_path, "G1 URDF");
    validateReadableFile(ulh01_urdf_path, "ULH01 URDF");
    const auto config = loadAnkleDynamicsQPConfig(controller_config_path);

    auto node = std::make_shared<ulh_low_level_controller::AnkleDynamicsQPROS>(
      g1_urdf_path, ulh01_urdf_path, config);
    RCLCPP_INFO(
      node->get_logger(),
      "Started ankle dynamics QP ROS node with G1 URDF '%s', ULH01 URDF '%s', config '%s'",
      g1_urdf_path.c_str(), ulh01_urdf_path.c_str(), controller_config_path.c_str());

    rclcpp::spin(node);
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("ankle_dynamic_qp_node"), "%s", error.what());
  }

  rclcpp::shutdown();
  return 0;
}
