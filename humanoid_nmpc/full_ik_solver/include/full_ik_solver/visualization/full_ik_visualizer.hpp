#pragma once

#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include "full_ik_solver/common.hpp"

namespace full_ik_solver
{

// FullIkVisualizer owns all ROS outputs derived from FullIkOutput.
//
// Input:
// - FullIkOutput from the solver and FullIkConfig output/topic settings.
//
// Output:
// - /joint_states, optional base TF, status text, CoM/support polygon, CoM
//   projection marker, and hand target markers.
//
// Main public API:
// - publish() emits one complete visualization/output frame.
//
// Target/core function:
// - publishJointState() merges side-indexed arm/leg joint vectors into the
//   configured full G1 joint-state order.
class FullIkVisualizer
{
public:
  FullIkVisualizer(rclcpp::Node & node, const FullIkConfig & config);

  void publish(const FullIkOutput & output);

private:
  void publishJointState(const rclcpp::Time & stamp, const FullIkOutput & output);
  void publishBaseTf(const rclcpp::Time & stamp, const FullIkOutput & output);
  void publishComAndSupport(const rclcpp::Time & stamp, const FullIkOutput & output);
  void publishComProjection(const rclcpp::Time & stamp, const FullIkOutput & output);
  void publishHandTargets(const rclcpp::Time & stamp, const FullIkOutput & output);
  void syncOutputJointState(
    const std::vector<std::string> & names,
    const std::vector<double> & positions,
    const std::vector<double> & velocities);

  rclcpp::Node & node_;
  FullIkConfig config_;
  std::vector<double> output_joint_positions_;
  std::vector<double> output_joint_velocities_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr com_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr polygon_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr hand_targets_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr com_projection_pub_;
};

}  // namespace full_ik_solver
