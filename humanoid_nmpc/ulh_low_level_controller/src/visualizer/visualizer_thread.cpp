#include "visualizer/visualizer_thread.h"

#include <geometry_msgs/msg/transform_stamped.hpp>

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <utility>

namespace ulh_low_level_controller
{

VisualizerThread::VisualizerThread(
  RobotBackEndInterface & robot_backend,
  rclcpp::Node::SharedPtr node,
  const double running_hz,
  std::string joint_states_topic,
  std::string world_frame_id,
  std::string base_frame_id)
: robot_backend_(robot_backend),
  node_(std::move(node)),
  world_frame_id_(std::move(world_frame_id)),
  base_frame_id_(std::move(base_frame_id))
{
  if (node_ == nullptr) {
    throw std::invalid_argument("VisualizerThread requires a ROS 2 node");
  }
  if (!std::isfinite(running_hz) || running_hz <= 0.0) {
    throw std::invalid_argument("Visualizer rate must be positive and finite");
  }
  if (joint_states_topic.empty() || world_frame_id_.empty() || base_frame_id_.empty()) {
    throw std::invalid_argument("Visualizer topics and frame IDs must not be empty");
  }

  period_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(1.0 / running_hz));
  if (period_.count() <= 0) {
    throw std::invalid_argument("Visualizer period is below clock resolution");
  }

  joint_state_publisher_ =
    node_->create_publisher<sensor_msgs::msg::JointState>(joint_states_topic, 10);
  clock_publisher_ =
    node_->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
  transform_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(node_);
}

VisualizerThread::~VisualizerThread()
{
  stop();
}

void VisualizerThread::start()
{
  if (running_.load()) {
    return;
  }
  if (worker_.joinable()) {
    worker_.join();
  }

  {
    std::lock_guard<std::mutex> lock(worker_exception_mutex_);
    worker_exception_ = nullptr;
  }
  stop_requested_.store(false);
  running_.store(true);
  try {
    worker_ = std::thread(&VisualizerThread::visualizationLoop, this);
  } catch (...) {
    running_.store(false);
    throw;
  }
}

void VisualizerThread::stop()
{
  stop_requested_.store(true);
  if (worker_.joinable()) {
    worker_.join();
  }
  running_.store(false);
}

bool VisualizerThread::isRunning() const noexcept
{
  return running_.load();
}

void VisualizerThread::rethrowWorkerException() const
{
  std::lock_guard<std::mutex> lock(worker_exception_mutex_);
  if (worker_exception_ != nullptr) {
    std::rethrow_exception(worker_exception_);
  }
}

void VisualizerThread::visualizationLoop()
{
  JointStates joint_states;
  BaseState base_state;
  auto next_wakeup = std::chrono::steady_clock::now();

  try {
    while (!stop_requested_.load() && rclcpp::ok()) {
      if (robot_backend_.getRobotStates(joint_states, base_state)) {
        publishState(joint_states, base_state);
      }

      next_wakeup += period_;
      const auto now = std::chrono::steady_clock::now();
      if (now > next_wakeup + period_) {
        next_wakeup = now;
      }
      std::this_thread::sleep_until(next_wakeup);
    }
  } catch (...) {
    {
      std::lock_guard<std::mutex> lock(worker_exception_mutex_);
      worker_exception_ = std::current_exception();
    }
    std::cerr << "Visualizer thread stopped after an exception" << std::endl;
  }
  running_.store(false);
}

void VisualizerThread::publishState(
  const JointStates & joint_states,
  const BaseState & base_state)
{
  const auto stamp = simulationTime(joint_states.observation_timestamp);

  rosgraph_msgs::msg::Clock clock_message;
  clock_message.clock = stamp;
  clock_publisher_->publish(clock_message);

  sensor_msgs::msg::JointState joint_state_message;
  joint_state_message.header.stamp = stamp;
  joint_state_message.name = joint_states.joint_names;
  joint_state_message.position = joint_states.joint_position;
  joint_state_message.velocity = joint_states.joint_velocity;
  joint_state_message.effort = joint_states.joint_torque_estimate;
  joint_state_publisher_->publish(joint_state_message);

  geometry_msgs::msg::TransformStamped base_transform;
  base_transform.header.stamp = stamp;
  base_transform.header.frame_id = world_frame_id_;
  base_transform.child_frame_id = base_frame_id_;
  base_transform.transform.translation.x = base_state.position[0];
  base_transform.transform.translation.y = base_state.position[1];
  base_transform.transform.translation.z = base_state.position[2];
  base_transform.transform.rotation.w = base_state.orientation[0];
  base_transform.transform.rotation.x = base_state.orientation[1];
  base_transform.transform.rotation.y = base_state.orientation[2];
  base_transform.transform.rotation.z = base_state.orientation[3];
  transform_broadcaster_->sendTransform(base_transform);
}

rclcpp::Time VisualizerThread::simulationTime(const double seconds)
{
  if (!std::isfinite(seconds) || seconds < 0.0) {
    throw std::invalid_argument("Simulator timestamp must be finite and non-negative");
  }
  return rclcpp::Time(
    static_cast<std::int64_t>(std::llround(seconds * 1.0e9)), RCL_ROS_TIME);
}

}  // namespace ulh_low_level_controller
