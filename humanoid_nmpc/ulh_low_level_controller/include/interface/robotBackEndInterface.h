#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <atomic>
#include <chrono>
#include <exception>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "common.h"

namespace ulh_low_level_controller
{

class RobotBackEndInterface
{
public:
  virtual ~RobotBackEndInterface();

  RobotBackEndInterface(const RobotBackEndInterface &) = delete;
  RobotBackEndInterface & operator=(const RobotBackEndInterface &) = delete;

  virtual void start() = 0;
  virtual void stop() = 0;
  virtual bool isRunning() const noexcept = 0;
  virtual void rethrowWorkerException() const = 0;

  bool getRobotStates(JointStates & joint_states, BaseState & base_state) const;
  JointStates getJointStates() const;
  BaseState getBaseState() const;

  void setJointCmd(const JointCmd & command);
  void setJointTorques(
    const std::vector<std::string> & joint_names,
    const std::vector<double> & joint_torques);
  JointCmd getDefaultJointCmd() const;
  std::vector<std::string> getJointNames() const;

protected:
  RobotBackEndInterface(
    const std::string & monitor_config_path,
    rclcpp::Node::SharedPtr monitor_node);

  void initializeStateBuffers(
    JointStates joint_states,
    BaseState base_state,
    JointCmd default_command);
  void publishRobotStates(const JointStates & joint_states, const BaseState & base_state);
  void copyJointCmd(JointCmd & command) const;
  void startMonitorThread();
  void stopMonitorThread();
  void rethrowMonitorException() const;

private:
  struct MonitorConfig
  {
    bool enabled{true};
    double publish_rate_hz{100.0};
    std::size_t qos_depth{10};
    std::string joint_states_topic{"robot_backend/received_joint_states"};
    std::string joint_commands_topic{"robot_backend/received_joint_commands"};
  };

  static MonitorConfig loadMonitorConfig(const std::string & monitor_config_path);
  static sensor_msgs::msg::JointState jointStateMessage(const JointStates & state);
  static sensor_msgs::msg::JointState jointCommandMessage(
    const JointCmd & command,
    double observation_timestamp);
  void monitorLoop();

  void validateJointStates(const JointStates & joint_states) const;
  void validateBaseState(const BaseState & base_state) const;
  void validateJointCmd(const JointCmd & command) const;

  mutable std::mutex state_mutex_;
  JointStates joint_states_;
  BaseState base_state_;
  bool state_initialized_{false};

  mutable std::mutex command_mutex_;
  JointCmd joint_command_;
  JointCmd default_joint_command_;

  std::vector<std::string> joint_names_;
  std::unordered_map<std::string, std::size_t> joint_index_by_name_;
  bool buffers_initialized_{false};

  MonitorConfig monitor_config_;
  rclcpp::Node::SharedPtr monitor_node_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr
    monitor_joint_states_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr
    monitor_joint_commands_publisher_;
  std::chrono::nanoseconds monitor_period_{};
  std::atomic<bool> monitor_stop_requested_{false};
  std::atomic<bool> monitor_running_{false};
  std::thread monitor_worker_;
  mutable std::mutex monitor_exception_mutex_;
  std::exception_ptr monitor_exception_;
};

}  // namespace ulh_low_level_controller
