#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include "2wd_2ws_controller/2WD2WSController.h"
#include "dynamic_qp/AnkleDynamicQP.h"
#include "interface/robotBackEndInterface.h"
#include "mujoco_simulator/mujoco_simulator.h"
#include "visualizer/visualizer_thread.h"

namespace
{

std::string packageFile(const std::string & package, const std::string & relative_path)
{
  return (
    std::filesystem::path(ament_index_cpp::get_package_share_directory(package)) /
    relative_path).string();
}

std::chrono::nanoseconds periodFromRate(const double rate_hz)
{
  if (!std::isfinite(rate_hz) || rate_hz <= 0.0) {
    throw std::invalid_argument("Loop rate must be positive and finite");
  }
  const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(1.0 / rate_hz));
  if (period.count() <= 0) {
    throw std::invalid_argument("Loop period is below clock resolution");
  }
  return period;
}

double loadRuntimeRateScale(const std::string & controller_config_path)
{
  const auto root = YAML::LoadFile(controller_config_path);
  if (!root["runtime_rate_scale"]) {
    return 1.0;
  }

  const double scale = root["runtime_rate_scale"].as<double>();
  if (!std::isfinite(scale) || scale <= 0.0 || scale > 1.0) {
    throw std::invalid_argument(
            "controller.yaml runtime_rate_scale must be finite and in (0, 1]");
  }
  return scale;
}

bool loadControllerThreadEnabled(
  const std::string & controller_config_path,
  const std::string & controller_section)
{
  const auto root = YAML::LoadFile(controller_config_path);
  const auto controller = root[controller_section];
  if (!controller) {
    throw std::invalid_argument(
            "controller.yaml is missing controller section '" + controller_section + "'");
  }
  if (!controller["enabled"]) {
    throw std::invalid_argument(
            "controller.yaml section '" + controller_section +
            "' must contain an enabled flag");
  }
  return controller["enabled"].as<bool>();
}

ulh_low_level_controller::PlanarVelocity localCommand(
  const geometry_msgs::msg::TwistStamped & message,
  const std::string & expected_frame)
{
  if (message.header.frame_id != expected_frame) {
    throw std::invalid_argument(
            "Expected a local velocity command in frame '" + expected_frame +
            "', received '" + message.header.frame_id + "'");
  }
  return {
    message.twist.linear.x,
    message.twist.linear.y,
    message.twist.angular.z};
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("sim_core_loop_node");

  try {
    const auto model_path = node->declare_parameter<std::string>(
      "model_path", packageFile("wheel_g1_description", "mujoco/wheel_g1.xml"));
    const auto pd_config_path = node->declare_parameter<std::string>(
      "pd_config_path", packageFile("ulh_low_level_controller", "config/pd_param.yaml"));
    const auto monitor_config_path = node->declare_parameter<std::string>(
      "monitor_config_path", packageFile("ulh_low_level_controller", "config/monitor.yaml"));
    const auto qp_config_path = node->declare_parameter<std::string>(
      "qp_config_path", packageFile("ulh_low_level_controller", "config/controller.yaml"));
    const auto model_info_path = node->declare_parameter<std::string>(
      "model_info_path",
      packageFile("ulh_low_level_controller", "config/wheel_g1_model_info.yaml"));
    const auto robot_description =
      node->declare_parameter<std::string>("robot_description", "");
    if (robot_description.empty()) {
      throw std::invalid_argument(
              "robot_description must contain the flattened combined wheel-G1 URDF");
    }
    const auto simulation_rate_hz =
      node->declare_parameter<double>("simulation_rate_hz", 2000.0);
    const auto control_rate_hz =
      node->declare_parameter<double>("control_rate_hz", 500.0);
    const auto visualizer_rate_hz =
      node->declare_parameter<double>("visualizer_rate_hz", 150.0);
    const auto joint_states_topic =
      node->declare_parameter<std::string>("joint_states_topic", "joint_states");
    const auto world_frame_id =
      node->declare_parameter<std::string>("world_frame_id", "world");
    const auto base_frame_id =
      node->declare_parameter<std::string>("base_frame_id", "pelvis");
    const auto left_local_frame =
      node->declare_parameter<std::string>("left_local_frame", "left_ulh_attach_link");
    const auto right_local_frame =
      node->declare_parameter<std::string>("right_local_frame", "right_ulh_attach_link");
    const auto left_local_cmd_topic =
      node->declare_parameter<std::string>("left_local_cmd_topic", "left_2wd2ws/cmd_vel");
    const auto right_local_cmd_topic =
      node->declare_parameter<std::string>("right_local_cmd_topic", "right_2wd2ws/cmd_vel");
    const double runtime_rate_scale = loadRuntimeRateScale(qp_config_path);
    const bool enable_two_wd_two_ws = loadControllerThreadEnabled(
      qp_config_path, "2WD2WSQPController");
    const bool enable_ankle_dynamics_qp = loadControllerThreadEnabled(
      qp_config_path, "ankle_dynamics_qp");
    const double physics_wall_rate_hz = simulation_rate_hz * runtime_rate_scale;
    const double controller_wall_rate_hz = control_rate_hz * runtime_rate_scale;
    const auto control_period = periodFromRate(controller_wall_rate_hz);
    std::unique_ptr<ulh_low_level_controller::RobotBackEndInterface> robot_backend =
      std::make_unique<ulh_low_level_controller::MujocoSimulatorThread>(
      model_path, pd_config_path, monitor_config_path, node,
      simulation_rate_hz, control_rate_hz, runtime_rate_scale);
    auto safe_posture_command = robot_backend->getDefaultJointCmd();
    robot_backend->setJointCmd(safe_posture_command);

    ulh_low_level_controller::VisualizerThread visualizer(
      *robot_backend, node, visualizer_rate_hz, joint_states_topic,
      world_frame_id, base_frame_id);

    ulh_low_level_controller::TwoWDTwoWSController left_controller(
      qp_config_path,
      model_info_path,
      *robot_backend,
      ulh_low_level_controller::TwoWDTwoWSJointNames{
      left_local_frame,
      {"left_F_turn_joint", "left_R_turn_joint"},
      {"left_F_wheel_joint", "left_R_wheel_joint"}},
      controller_wall_rate_hz);
    ulh_low_level_controller::TwoWDTwoWSController right_controller(
      qp_config_path,
      model_info_path,
      *robot_backend,
      ulh_low_level_controller::TwoWDTwoWSJointNames{
      right_local_frame,
      {"right_F_turn_joint", "right_R_turn_joint"},
      {"right_F_wheel_joint", "right_R_wheel_joint"}},
      controller_wall_rate_hz);
    ulh_low_level_controller::AnkleDynamicsQP ankle_dynamics_controller(
      qp_config_path,
      model_info_path,
      robot_description,
      *robot_backend,
      controller_wall_rate_hz);

    const auto left_command_subscription =
      node->create_subscription<geometry_msgs::msg::TwistStamped>(
      left_local_cmd_topic, 10,
      [&left_controller, node](geometry_msgs::msg::TwistStamped::SharedPtr message) {
        try {
          left_controller.setLocalVelocityCommand(
            localCommand(*message, left_controller.localFrame()));
        } catch (const std::exception & error) {
          RCLCPP_WARN(node->get_logger(), "Rejected left local command: %s", error.what());
        }
      });
    const auto right_command_subscription =
      node->create_subscription<geometry_msgs::msg::TwistStamped>(
      right_local_cmd_topic, 10,
      [&right_controller, node](geometry_msgs::msg::TwistStamped::SharedPtr message) {
        try {
          right_controller.setLocalVelocityCommand(
            localCommand(*message, right_controller.localFrame()));
        } catch (const std::exception & error) {
          RCLCPP_WARN(node->get_logger(), "Rejected right local command: %s", error.what());
        }
      });
    (void)left_command_subscription;
    (void)right_command_subscription;

    robot_backend->start();
    RCLCPP_INFO(
      node->get_logger(),
      "MuJoCo simulator thread initialized: simulated physics=%.1f Hz (wall=%.1f Hz), "
      "simulated internal PD=%.1f Hz (wall=%.1f Hz)",
      simulation_rate_hz, physics_wall_rate_hz,
      control_rate_hz, controller_wall_rate_hz);
    if (enable_ankle_dynamics_qp) {
      ankle_dynamics_controller.start();
      RCLCPP_INFO(
        node->get_logger(),
        "AnkleDynamicsQP thread initialized at %.1f simulated Hz (%.1f wall Hz) "
        "with six interface-wrench variables",
        control_rate_hz, controller_wall_rate_hz);
    } else {
      RCLCPP_WARN(node->get_logger(), "AnkleDynamicsQP is disabled");
    }
    if (enable_two_wd_two_ws) {
      left_controller.start();
      RCLCPP_INFO(
        node->get_logger(),
        "Left 2WD-2WS controller thread initialized at %.1f simulated Hz "
        "(%.1f wall Hz) in frame '%s'",
        control_rate_hz, controller_wall_rate_hz, left_controller.localFrame().c_str());
      right_controller.start();
      RCLCPP_INFO(
        node->get_logger(),
        "Right 2WD-2WS controller thread initialized at %.1f simulated Hz "
        "(%.1f wall Hz) in frame '%s'",
        control_rate_hz, controller_wall_rate_hz, right_controller.localFrame().c_str());
    } else {
      RCLCPP_WARN(node->get_logger(), "Both 2WD-2WS controller threads are disabled");
    }
    visualizer.start();
    RCLCPP_INFO(
      node->get_logger(), "Visualizer thread initialized at %.1f Hz",
      visualizer_rate_hz);
    RCLCPP_INFO(
      node->get_logger(),
      "Stage-three loop started: runtime_rate_scale=%.3f, simulated physics=%.1f Hz, "
      "simulated PD/control=%.1f Hz, wall physics=%.1f Hz, wall control=%.1f Hz, "
      "visualization=%.1f wall Hz, controllers=[2WD2WS:%s AnkleDynamicsQP:%s], "
      "joints=%zu local_frames=[%s, %s]",
      runtime_rate_scale, simulation_rate_hz, control_rate_hz,
      physics_wall_rate_hz, controller_wall_rate_hz, visualizer_rate_hz,
      enable_two_wd_two_ws ? "enabled" : "disabled",
      enable_ankle_dynamics_qp ? "enabled" : "disabled",
      safe_posture_command.joint_names.size(),
      left_controller.localFrame().c_str(), right_controller.localFrame().c_str());

    try {
      auto next_wakeup = std::chrono::steady_clock::now();
      auto next_phase3_diagnostic = next_wakeup;
      while (rclcpp::ok()) {
        robot_backend->rethrowWorkerException();
        if (enable_ankle_dynamics_qp) {
          ankle_dynamics_controller.rethrowWorkerException();
        }
        if (enable_two_wd_two_ws) {
          left_controller.rethrowWorkerException();
          right_controller.rethrowWorkerException();
        }
        visualizer.rethrowWorkerException();
        if (!robot_backend->isRunning()) {
          throw std::runtime_error("Robot backend stopped unexpectedly");
        }
        if (enable_ankle_dynamics_qp && !ankle_dynamics_controller.isRunning()) {
          throw std::runtime_error("AnkleDynamicsQP controller thread stopped unexpectedly");
        }
        if (enable_two_wd_two_ws &&
          (!left_controller.isRunning() || !right_controller.isRunning()))
        {
          throw std::runtime_error("A 2WD-2WS controller thread stopped unexpectedly");
        }
        if (!visualizer.isRunning()) {
          throw std::runtime_error("Visualizer stopped unexpectedly");
        }

        ulh_low_level_controller::JointStates joint_states;
        ulh_low_level_controller::BaseState base_state;
        if (!robot_backend->getRobotStates(joint_states, base_state)) {
          throw std::runtime_error("Robot backend did not provide an initialized state");
        }
        if (joint_states.joint_names != safe_posture_command.joint_names) {
          throw std::runtime_error("Robot backend joint schema changed while running");
        }

        const auto diagnostic_now = std::chrono::steady_clock::now();
        if (diagnostic_now >= next_phase3_diagnostic) {
          ulh_low_level_controller::AnkleDynamicsQP::Result result;
          if (enable_ankle_dynamics_qp &&
            ankle_dynamics_controller.getLastResult(result))
          {
            RCLCPP_INFO(
              node->get_logger(),
              "Phase3 t=%.3f ok=%d roll=[%.4f %.4f] "
              "wrenchL=[%.2f %.2f %.2f] wrenchR=[%.2f %.2f %.2f] "
              "hip_ff=[%.2f %.2f] ankle_ff=[%.2f %.2f] status=%s",
              result.observation_timestamp, result.success,
              result.left_module_roll, result.right_module_roll,
              result.left_lateral_force, result.left_vertical_force,
              result.left_roll_moment, result.right_lateral_force,
              result.right_vertical_force, result.right_roll_moment,
              result.left_hip_roll_feedforward, result.right_hip_roll_feedforward,
              result.left_ankle_roll_feedforward, result.right_ankle_roll_feedforward,
              result.status.c_str());
          }
          next_phase3_diagnostic = diagnostic_now + std::chrono::seconds(1);
        }

        rclcpp::spin_some(node);

        next_wakeup += control_period;
        const auto now = std::chrono::steady_clock::now();
        if (now > next_wakeup + control_period) {
          next_wakeup = now;
        }
        std::this_thread::sleep_until(next_wakeup);
      }
    } catch (...) {
      if (enable_ankle_dynamics_qp) {
        ankle_dynamics_controller.stop();
      }
      if (enable_two_wd_two_ws) {
        left_controller.stop();
        right_controller.stop();
      }
      visualizer.stop();
      robot_backend->stop();
      throw;
    }

    if (enable_ankle_dynamics_qp) {
      ankle_dynamics_controller.stop();
    }
    if (enable_two_wd_two_ws) {
      left_controller.stop();
      right_controller.stop();
    }
    visualizer.stop();
    robot_backend->stop();
  } catch (const std::exception & error) {
    RCLCPP_FATAL(node->get_logger(), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
