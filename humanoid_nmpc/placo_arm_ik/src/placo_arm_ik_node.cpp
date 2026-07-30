#include <algorithm>
#include <chrono>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <interactive_markers/interactive_marker_server.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/interactive_marker.hpp>
#include <visualization_msgs/msg/interactive_marker_control.hpp>
#include <visualization_msgs/msg/interactive_marker_feedback.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "placo_arm_ik/placo_arm_ik_solver.hpp"

namespace
{

struct PlacoArmIkNodeParams
{
  std::string side;
  std::string base_frame;
  std::string marker_name;
  std::string marker_server_namespace;
  std::string target_source;
  std::string tf_target_frame;
  std::string tf_elbow_target_frame;
  double marker_scale = 0.0;
  double publish_rate = 0.0;
  placo_arm_ik::PlacoArmIkSolverParams solver;
};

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

std::vector<std::string> armJointNames(const std::string & side)
{
  return {
    side + "_shoulder_pitch_joint",
    side + "_shoulder_roll_joint",
    side + "_shoulder_yaw_joint",
    side + "_elbow_joint",
    side + "_wrist_roll_joint",
    side + "_wrist_pitch_joint",
    side + "_wrist_yaw_joint",
  };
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

class PlacoArmIkNode final : public rclcpp::Node
{
public:
  PlacoArmIkNode()
  : Node("placo_arm_ik"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_)
  {
    params_ = loadParams();
    solver_ = std::make_unique<placo_arm_ik::PlacoArmIkSolver>(params_.solver);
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
  PlacoArmIkNodeParams loadParams()
  {
    PlacoArmIkNodeParams params;
    params.side = declare_parameter<std::string>("robot.side", "left");
    if (params.side != "left" && params.side != "right") {
      throw std::runtime_error("robot.side must be 'left' or 'right'");
    }

    const auto g1_share = ament_index_cpp::get_package_share_directory("g1_description");
    const auto default_urdf = g1_share + "/urdf/g1_" + params.side + "_arm.urdf";

    params.base_frame = declare_parameter<std::string>("robot.base_frame", "torso_link");
    params.solver.urdf_path = declare_parameter<std::string>("robot.urdf_path", "");
    params.solver.ee_frame =
      declare_parameter<std::string>("robot.ee_frame", params.side + "_wrist_yaw_link");
    params.solver.elbow_frame =
      declare_parameter<std::string>("robot.elbow_frame", params.side + "_elbow_link");
    params.marker_name =
      declare_parameter<std::string>("interactive_marker.name", "placo_arm_ik_target");
    params.marker_server_namespace =
      declare_parameter<std::string>("interactive_marker.server_namespace", "placo_arm_ik_marker");
    params.marker_scale = declareNumericParameter("interactive_marker.scale", 0.22);
    params.target_source = declare_parameter<std::string>("target.source", "interactive_marker");
    params.tf_target_frame = declare_parameter<std::string>(
      "target.tf_frame", "g1_" + params.side + "_hand_target");
    params.solver.use_elbow_task = declare_parameter<bool>("target.use_elbow", false);
    params.tf_elbow_target_frame = declare_parameter<std::string>(
      "target.elbow_tf_frame", "g1_" + params.side + "_elbow_target");
    params.publish_rate = declareNumericParameter("solver.publish_rate");
    params.solver.hz = declareNumericParameter("solver.hz");
    params.solver.joint_velocity_limit =
      declareNumericParameter("solver.joint_velocity_limit");
    params.solver.position_weight = declareNumericParameter("solver.weights.position");
    params.solver.orientation_weight = declareNumericParameter("solver.weights.orientation");
    params.solver.elbow_position_weight =
      declareNumericParameter("solver.weights.elbow_position", 0.0);
    params.solver.regularization_weight =
      declareNumericParameter("solver.weights.regularization");
    params.solver.position_deadband = declareNumericParameter("solver.deadband.position", 0.0);
    params.solver.orientation_deadband = declareNumericParameter("solver.deadband.orientation", 0.0);
    params.solver.elbow_position_deadband =
      declareNumericParameter("solver.deadband.elbow_position", 0.0);

    if (params.solver.urdf_path.empty()) {
      params.solver.urdf_path = default_urdf;
    }
    params.solver.joint_names = armJointNames(params.side);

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
    if (params.solver.use_elbow_task && params.target_source != "tf") {
      throw std::runtime_error("target.use_elbow is only supported when target.source is 'tf'");
    }
    if (params.solver.use_elbow_task && params.tf_elbow_target_frame.empty()) {
      throw std::runtime_error("target.elbow_tf_frame must not be empty when target.use_elbow is true");
    }
    if (params.publish_rate <= 0.0 || params.marker_scale <= 0.0) {
      throw std::runtime_error("solver.publish_rate and interactive_marker.scale must be positive");
    }
    return params;
  }

  double declareNumericParameter(const std::string & name)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.dynamic_typing = true;
    return numericParameterValue(name, declare_parameter(name, rclcpp::ParameterValue{}, descriptor));
  }

  double declareNumericParameter(const std::string & name, double default_value)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.dynamic_typing = true;
    return numericParameterValue(
      name, declare_parameter(name, rclcpp::ParameterValue(default_value), descriptor));
  }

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
    try {
      std::lock_guard<std::mutex> lock(target_mutex_);
      solver_->step();
    } catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "PlaCo IK solve failed: %s", e.what());
    }
  }

  void publishJointState()
  {
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = now();
    msg.name = params_.solver.joint_names;
    msg.position = solver_->jointPositions();
    joint_state_pub_->publish(msg);
  }

  PlacoArmIkNodeParams params_;
  std::unique_ptr<placo_arm_ik::PlacoArmIkSolver> solver_;
  std::mutex target_mutex_;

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
