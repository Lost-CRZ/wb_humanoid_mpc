#include <algorithm>
#include <chrono>
#include <exception>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <interactive_markers/interactive_marker_server.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/interactive_marker.hpp>
#include <visualization_msgs/msg/interactive_marker_control.hpp>
#include <visualization_msgs/msg/interactive_marker_feedback.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "humanoid_ik_common/ik_candidate_validator.hpp"
#include "placo_arm_ik/placo_arm_ik_config_loader.hpp"
#include "placo_arm_ik/placo_arm_ik_solver.hpp"

namespace
{

Eigen::Affine3d poseMsgToEigen(const geometry_msgs::msg::Pose & pose)
{
  Eigen::Affine3d out = Eigen::Affine3d::Identity();
  out.translation() = Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
  Eigen::Quaterniond q(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
  if (q.norm() < 1e-9) {
    q = Eigen::Quaterniond::Identity();
  }
  out.linear() = q.normalized().toRotationMatrix();
  return out;
}

geometry_msgs::msg::Pose eigenToPoseMsg(const Eigen::Affine3d & transform)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = transform.translation().x();
  pose.position.y = transform.translation().y();
  pose.position.z = transform.translation().z();
  const Eigen::Quaterniond q(transform.rotation());
  pose.orientation.w = q.w();
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  return pose;
}

Eigen::Affine3d transformMsgToEigen(const geometry_msgs::msg::TransformStamped & msg)
{
  Eigen::Affine3d out = Eigen::Affine3d::Identity();
  out.translation() = Eigen::Vector3d(
    msg.transform.translation.x,
    msg.transform.translation.y,
    msg.transform.translation.z);
  Eigen::Quaterniond q(
    msg.transform.rotation.w,
    msg.transform.rotation.x,
    msg.transform.rotation.y,
    msg.transform.rotation.z);
  if (q.norm() < 1e-9) {
    q = Eigen::Quaterniond::Identity();
  }
  out.linear() = q.normalized().toRotationMatrix();
  return out;
}

visualization_msgs::msg::Marker makeTargetMarker()
{
  visualization_msgs::msg::Marker marker;
  marker.type = visualization_msgs::msg::Marker::SPHERE;
  marker.scale.x = 0.055;
  marker.scale.y = 0.055;
  marker.scale.z = 0.055;
  marker.color.r = 0.1f;
  marker.color.g = 0.7f;
  marker.color.b = 1.0f;
  marker.color.a = 0.85f;
  return marker;
}

visualization_msgs::msg::InteractiveMarkerControl makeControl(
  const std::string & name,
  double x,
  double y,
  double z,
  uint8_t mode)
{
  visualization_msgs::msg::InteractiveMarkerControl control;
  control.orientation.w = 1.0;
  control.orientation.x = x;
  control.orientation.y = y;
  control.orientation.z = z;
  control.name = name;
  control.interaction_mode = mode;
  return control;
}

}  // namespace

class PlacoArmIkNode final : public rclcpp::Node
{
public:
  PlacoArmIkNode()
  : Node("placo_arm_ik"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_)
  {
    placo_arm_ik::PlacoArmIkConfigLoader config_loader(*this);
    params_ = config_loader.load();
    solver_ = std::make_unique<placo_arm_ik::PlacoArmIkSolver>(params_.solver);
    accepted_joint_positions_ = solver_->jointPositions();
    joint_state_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    if (params_.target_source == "interactive_marker") {
      setupInteractiveMarker();
    }

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / params_.publish_rate),
      [this]() {
        updateTfTarget();
        stepIk();
        publishJointState();
      });

    RCLCPP_INFO(
      get_logger(), "placo_arm_ik ready: side=%s urdf=%s ee_frame=%s target_source=%s",
      params_.side.c_str(), params_.solver.urdf_path.c_str(), params_.solver.ee_frame.c_str(),
      params_.target_source.c_str());
  }

private:
  void setupInteractiveMarker()
  {
    marker_server_ = std::make_unique<interactive_markers::InteractiveMarkerServer>(
      params_.marker_server_namespace,
      get_node_base_interface(),
      get_node_clock_interface(),
      get_node_logging_interface(),
      get_node_topics_interface(),
      get_node_services_interface());

    visualization_msgs::msg::InteractiveMarker marker;
    marker.header.frame_id = params_.base_frame;
    marker.header.stamp = now();
    marker.name = params_.marker_name;
    marker.description = params_.side + " G1 wrist IK target";
    marker.scale = params_.marker_scale;
    marker.pose = eigenToPoseMsg(solver_->targetPose());

    visualization_msgs::msg::InteractiveMarkerControl visual;
    visual.always_visible = true;
    visual.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::MOVE_ROTATE_3D;
    visual.markers.push_back(makeTargetMarker());
    marker.controls.push_back(visual);

    marker.controls.push_back(makeControl(
      "move_x", 1.0, 0.0, 0.0, visualization_msgs::msg::InteractiveMarkerControl::MOVE_AXIS));
    marker.controls.push_back(makeControl(
      "rotate_x", 1.0, 0.0, 0.0, visualization_msgs::msg::InteractiveMarkerControl::ROTATE_AXIS));
    marker.controls.push_back(makeControl(
      "move_y", 0.0, 1.0, 0.0, visualization_msgs::msg::InteractiveMarkerControl::MOVE_AXIS));
    marker.controls.push_back(makeControl(
      "rotate_y", 0.0, 1.0, 0.0, visualization_msgs::msg::InteractiveMarkerControl::ROTATE_AXIS));
    marker.controls.push_back(makeControl(
      "move_z", 0.0, 0.0, 1.0, visualization_msgs::msg::InteractiveMarkerControl::MOVE_AXIS));
    marker.controls.push_back(makeControl(
      "rotate_z", 0.0, 0.0, 1.0, visualization_msgs::msg::InteractiveMarkerControl::ROTATE_AXIS));

    marker_server_->insert(
      marker,
      [this](const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr feedback) {
        processMarkerFeedback(feedback);
      });
    marker_server_->applyChanges();
  }

  void processMarkerFeedback(
    const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr & feedback)
  {
    if (feedback->event_type != visualization_msgs::msg::InteractiveMarkerFeedback::POSE_UPDATE &&
      feedback->event_type != visualization_msgs::msg::InteractiveMarkerFeedback::MOUSE_UP)
    {
      return;
    }

    std::lock_guard<std::mutex> lock(target_mutex_);
    solver_->setTargetPose(poseMsgToEigen(feedback->pose));
  }

  void updateTfTarget()
  {
    if (params_.target_source != "tf") {
      return;
    }

    try {
      const auto tf_msg = tf_buffer_.lookupTransform(
        params_.base_frame, params_.tf_target_frame, tf2::TimePointZero);
      std::lock_guard<std::mutex> lock(target_mutex_);
      solver_->setTargetPose(transformMsgToEigen(tf_msg));
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Waiting for IK target TF %s -> %s: %s",
        params_.base_frame.c_str(), params_.tf_target_frame.c_str(), e.what());
    }

    if (!params_.solver.use_elbow_task) {
      return;
    }

    try {
      const auto tf_msg = tf_buffer_.lookupTransform(
        params_.base_frame, params_.tf_elbow_target_frame, tf2::TimePointZero);
      std::lock_guard<std::mutex> lock(target_mutex_);
      solver_->setElbowTargetPosition(transformMsgToEigen(tf_msg).translation());
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Waiting for IK elbow target TF %s -> %s: %s",
        params_.base_frame.c_str(), params_.tf_elbow_target_frame.c_str(), e.what());
    }
  }

  void stepIk()
  {
    const auto seed = accepted_joint_positions_;
    try {
      std::lock_guard<std::mutex> lock(target_mutex_);
      solver_->setJointPositions(seed);
      const auto seed_pose = solver_->currentEePose();
      const auto target_pose = solver_->targetPose();
      solver_->step();
      const auto candidate = solver_->jointPositions();
      const auto candidate_pose = solver_->currentEePose();

      std::string rejection_reason;
      if (candidateAccepted(seed, candidate, seed_pose, candidate_pose, target_pose, rejection_reason)) {
        accepted_joint_positions_ = candidate;
      } else {
        solver_->setJointPositions(seed);
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "PlaCo arm IK candidate rejected: %s", rejection_reason.c_str());
      }
    } catch (const std::exception & e) {
      try {
        solver_->setJointPositions(seed);
      } catch (const std::exception &) {
      }
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "PlaCo IK solve failed: %s", e.what());
    }
  }

  bool candidateAccepted(
    const std::vector<double> & seed,
    const std::vector<double> & candidate,
    const Eigen::Affine3d & seed_pose,
    const Eigen::Affine3d & candidate_pose,
    const Eigen::Affine3d & target_pose,
    std::string & rejection_reason) const
  {
    humanoid_ik_common::IkCandidateCheckParams check_params;
    check_params.max_position_error = params_.acceptance_max_position_error;
    check_params.max_orientation_error = params_.acceptance_max_orientation_error;
    check_params.max_position_error_increase = params_.acceptance_max_position_error_increase;
    check_params.max_orientation_error_increase = params_.acceptance_max_orientation_error_increase;
    check_params.max_joint_delta = params_.acceptance_max_joint_delta;

    humanoid_ik_common::IkCandidateCheckInput check_input;
    check_input.label = params_.side + " arm";
    check_input.seed_joints = seed;
    check_input.candidate_joints = candidate;
    check_input.seed_ee_pose = seed_pose;
    check_input.candidate_ee_pose = candidate_pose;
    check_input.target_pose = target_pose;

    const auto result =
      humanoid_ik_common::IkCandidateValidator::validate(check_params, check_input);
    rejection_reason = result.reason;
    return result.accepted;
  }

  void publishJointState()
  {
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = now();
    msg.name = params_.solver.joint_names;
    msg.position = accepted_joint_positions_;
    joint_state_pub_->publish(msg);
  }

  placo_arm_ik::PlacoArmIkNodeParams params_;
  std::unique_ptr<placo_arm_ik::PlacoArmIkSolver> solver_;
  std::mutex target_mutex_;
  std::vector<double> accepted_joint_positions_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  std::unique_ptr<interactive_markers::InteractiveMarkerServer> marker_server_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<PlacoArmIkNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("placo_arm_ik"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
