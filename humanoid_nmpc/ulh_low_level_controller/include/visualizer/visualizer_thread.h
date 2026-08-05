#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <atomic>
#include <chrono>
#include <exception>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "interface/robotBackEndInterface.h"

namespace ulh_low_level_controller
{

class VisualizerThread
{
public:
  VisualizerThread(
    RobotBackEndInterface & robot_backend,
    rclcpp::Node::SharedPtr node,
    double running_hz,
    std::string joint_states_topic = "joint_states",
    std::string world_frame_id = "world",
    std::string base_frame_id = "pelvis");
  ~VisualizerThread();

  VisualizerThread(const VisualizerThread &) = delete;
  VisualizerThread & operator=(const VisualizerThread &) = delete;

  void start();
  void stop();
  bool isRunning() const noexcept;
  void rethrowWorkerException() const;

private:
  void visualizationLoop();
  void publishState(const JointStates & joint_states, const BaseState & base_state);
  static rclcpp::Time simulationTime(double seconds);

  RobotBackEndInterface & robot_backend_;
  rclcpp::Node::SharedPtr node_;
  std::chrono::nanoseconds period_{};
  std::string world_frame_id_;
  std::string base_frame_id_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_publisher_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_publisher_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> transform_broadcaster_;

  std::atomic<bool> stop_requested_{false};
  std::atomic<bool> running_{false};
  std::thread worker_;

  mutable std::mutex worker_exception_mutex_;
  std::exception_ptr worker_exception_;
};

}  // namespace ulh_low_level_controller
