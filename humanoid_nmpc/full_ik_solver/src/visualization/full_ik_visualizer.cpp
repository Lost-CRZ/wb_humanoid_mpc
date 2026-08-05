#include "full_ik_solver/visualization/full_ik_visualizer.hpp"

#include <algorithm>

#include <visualization_msgs/msg/marker.hpp>

namespace full_ik_solver
{
namespace
{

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

geometry_msgs::msg::Point projectedPointMsg(const Eigen::Vector3d & point, double z)
{
  geometry_msgs::msg::Point msg;
  msg.x = point.x();
  msg.y = point.y();
  msg.z = z;
  return msg;
}

visualization_msgs::msg::Marker targetMarker(
  const rclcpp::Time & stamp,
  const std::string & frame,
  int id,
  const std::optional<Eigen::Affine3d> & target,
  float red,
  float green,
  float blue)
{
  visualization_msgs::msg::Marker marker;
  marker.header.stamp = stamp;
  marker.header.frame_id = frame;
  marker.ns = "hand_targets";
  marker.id = id;
  marker.type = visualization_msgs::msg::Marker::CUBE;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = 0.055;
  marker.scale.y = 0.055;
  marker.scale.z = 0.055;
  marker.color.r = red;
  marker.color.g = green;
  marker.color.b = blue;
  marker.color.a = 0.95f;
  marker.lifetime = rclcpp::Duration::from_seconds(0.25);

  if (!target.has_value()) {
    marker.action = visualization_msgs::msg::Marker::DELETE;
    return marker;
  }

  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.position.x = target->translation().x();
  marker.pose.position.y = target->translation().y();
  marker.pose.position.z = target->translation().z();
  const Eigen::Quaterniond q(target->rotation());
  marker.pose.orientation.w = q.w();
  marker.pose.orientation.x = q.x();
  marker.pose.orientation.y = q.y();
  marker.pose.orientation.z = q.z();
  return marker;
}

}  // namespace

FullIkVisualizer::FullIkVisualizer(rclcpp::Node & node, const FullIkConfig & config)
: node_(node), config_(config)
{
  output_joint_positions_.assign(config_.output_joint_names.size(), 0.0);
  output_joint_velocities_.assign(config_.output_joint_names.size(), 0.0);
  for (const Side side : allSides()) {
    syncOutputJointState(
      config_.legParams(side).joint_names,
      config_.initialLegPositions(side),
      {});
  }

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(node_);
  joint_state_pub_ = node_.create_publisher<sensor_msgs::msg::JointState>(
    config_.output_joint_state_topic, 10);
  status_pub_ = node_.create_publisher<std_msgs::msg::String>("/full_ik/status", 10);
  com_pub_ = node_.create_publisher<geometry_msgs::msg::PointStamped>("/full_ik/com", 10);
  polygon_pub_ = node_.create_publisher<geometry_msgs::msg::PolygonStamped>("/full_ik/support_polygon", 10);
  hand_targets_pub_ = node_.create_publisher<visualization_msgs::msg::MarkerArray>(
    "/full_ik/hand_targets", 10);
  com_projection_pub_ = node_.create_publisher<visualization_msgs::msg::MarkerArray>(
    "/full_ik/com_projection", 10);
}

void FullIkVisualizer::publish(const FullIkOutput & output)
{
  const rclcpp::Time stamp = node_.now();
  publishJointState(stamp, output);
  publishBaseTf(stamp, output);
  publishHandTargets(stamp, output);
  publishComAndSupport(stamp, output);
  publishComProjection(stamp, output);

  std_msgs::msg::String status;
  status.data = output.status;
  status_pub_->publish(status);
}

void FullIkVisualizer::publishJointState(const rclcpp::Time & stamp, const FullIkOutput & output)
{
  for (const Side side : allSides()) {
    syncOutputJointState(
      config_.legParams(side).joint_names,
      output.legPositions(side),
      output.legVelocities(side));
    syncOutputJointState(
      config_.armParams(side).joint_names,
      output.armPositions(side),
      output.armVelocities(side));
  }

  sensor_msgs::msg::JointState joint_state;
  joint_state.header.stamp = stamp;
  joint_state.name = config_.output_joint_names;
  joint_state.position = output_joint_positions_;
  joint_state.velocity = output_joint_velocities_;
  joint_state_pub_->publish(joint_state);
}

void FullIkVisualizer::publishBaseTf(const rclcpp::Time & stamp, const FullIkOutput & output)
{
  if (!config_.publish_base_tf) {
    return;
  }
  tf_broadcaster_->sendTransform(eigenToTransformMsg(
    stamp, config_.world_frame, config_.base_frame, output.base_target));
}

void FullIkVisualizer::publishComAndSupport(const rclcpp::Time & stamp, const FullIkOutput & output)
{
  geometry_msgs::msg::PointStamped com_msg;
  com_msg.header.stamp = stamp;
  com_msg.header.frame_id = config_.world_frame;
  com_msg.point.x = output.com_world.x();
  com_msg.point.y = output.com_world.y();
  com_msg.point.z = output.com_world.z();
  com_pub_->publish(com_msg);

  geometry_msgs::msg::PolygonStamped polygon_msg;
  polygon_msg.header.stamp = stamp;
  polygon_msg.header.frame_id = config_.world_frame;
  for (const Eigen::Vector2d & point : output.support_polygon) {
    geometry_msgs::msg::Point32 p;
    p.x = static_cast<float>(point.x());
    p.y = static_cast<float>(point.y());
    p.z = 0.0f;
    polygon_msg.polygon.points.push_back(p);
  }
  polygon_pub_->publish(polygon_msg);
}

void FullIkVisualizer::publishComProjection(const rclcpp::Time & stamp, const FullIkOutput & output)
{
  if (!config_.publish_com_projection) {
    return;
  }

  visualization_msgs::msg::MarkerArray markers;
  visualization_msgs::msg::Marker com_marker;
  com_marker.header.stamp = stamp;
  com_marker.header.frame_id = config_.world_frame;
  com_marker.ns = "com_projection";
  com_marker.id = 0;
  com_marker.type = visualization_msgs::msg::Marker::SPHERE;
  com_marker.action = visualization_msgs::msg::Marker::ADD;
  com_marker.pose.position = projectedPointMsg(output.com_world, config_.projection_z);
  com_marker.pose.orientation.w = 1.0;
  com_marker.scale.x = 0.055;
  com_marker.scale.y = 0.055;
  com_marker.scale.z = 0.055;
  com_marker.color.r = 1.0f;
  com_marker.color.g = 0.15f;
  com_marker.color.b = 0.05f;
  com_marker.color.a = 0.95f;
  com_marker.lifetime = rclcpp::Duration::from_seconds(0.25);

  markers.markers.push_back(std::move(com_marker));
  com_projection_pub_->publish(markers);
}

void FullIkVisualizer::publishHandTargets(const rclcpp::Time & stamp, const FullIkOutput & output)
{
  visualization_msgs::msg::MarkerArray markers;
  markers.markers.push_back(targetMarker(
    stamp, config_.world_frame, 0, output.handTarget(Side::Left), 0.05f, 0.75f, 1.0f));
  markers.markers.push_back(targetMarker(
    stamp, config_.world_frame, 1, output.handTarget(Side::Right), 1.0f, 0.25f, 0.75f));
  hand_targets_pub_->publish(markers);
}

void FullIkVisualizer::syncOutputJointState(
  const std::vector<std::string> & names,
  const std::vector<double> & positions,
  const std::vector<double> & velocities)
{
  for (size_t source_index = 0; source_index < names.size(); ++source_index) {
    const std::vector<std::string>::const_iterator it = std::find(
      config_.output_joint_names.begin(), config_.output_joint_names.end(), names[source_index]);
    if (it == config_.output_joint_names.end()) {
      continue;
    }
    const size_t output_index = static_cast<size_t>(std::distance(config_.output_joint_names.cbegin(), it));
    if (source_index < positions.size()) {
      output_joint_positions_[output_index] = positions[source_index];
    }
    output_joint_velocities_[output_index] = source_index < velocities.size() ? velocities[source_index] : 0.0;
  }
}

}  // namespace full_ik_solver
