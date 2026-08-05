#include "dynamic_qp/AnkleDynamicQPROS.h"

#include <pinocchio/algorithm/joint-configuration.hpp>

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <string>

namespace ulh_low_level_controller
{

namespace
{

constexpr double kDefaultCentroidalPublishRateHz = 100.0;
constexpr double kDefaultDynamicsQPSolveRateHz = 500.0;
constexpr double kCentroidalMarkerScale = 0.4;
constexpr const char * kLeftAnkleRollJoint = "left_ankle_roll_joint";
constexpr const char * kRightAnkleRollJoint = "right_ankle_roll_joint";
constexpr const char * kDynamicsSolutionLayoutLabel =
  "left_Fx,left_Fy,left_Fz,left_M_roll,right_Fx,right_Fy,right_Fz,right_M_roll,"
  "left_tau_roll,right_tau_roll,max_friction_cone_violation";

bool finiteAt(const std::vector<double> & values, const std::size_t index)
{
  return index < values.size() && std::isfinite(values[index]);
}

double nonNegativeSqrt(const double value)
{
  return std::sqrt(std::max(0.0, value));
}

Eigen::Matrix3d rightHandedBasis(Eigen::Matrix3d basis)
{
  if (basis.determinant() < 0.0) {
    basis.col(2) *= -1.0;
  }
  return basis;
}

}  // namespace

AnkleDynamicsQPROS::AnkleDynamicsQPROS(
  const std::string & g1_urdf_path,
  const std::string & ulh01_urdf_path)
: AnkleDynamicsQPROS(g1_urdf_path, ulh01_urdf_path, AnkleDynamicsQP::Config{})
{
}

AnkleDynamicsQPROS::AnkleDynamicsQPROS(
  const std::string & g1_urdf_path,
  const std::string & ulh01_urdf_path,
  const AnkleDynamicsQP::Config & config)
: Node("ankle_dynamics_qp_ros"),
  AnkleDynamicsQP(g1_urdf_path, ulh01_urdf_path, config),
  g1_joint_index_(makeJointIndexMap(g1Model())),
  left_ulh01_joint_index_(makeJointIndexMap(leftUlh01Model())),
  right_ulh01_joint_index_(makeJointIndexMap(rightUlh01Model())),
  g1_q_(pinocchio::neutral(g1Model())),
  g1_v_(Eigen::VectorXd::Zero(g1Model().nv)),
  left_ulh01_q_(pinocchio::neutral(leftUlh01Model())),
  left_ulh01_v_(Eigen::VectorXd::Zero(leftUlh01Model().nv)),
  right_ulh01_q_(pinocchio::neutral(rightUlh01Model())),
  right_ulh01_v_(Eigen::VectorXd::Zero(rightUlh01Model().nv))
{
  const auto g1_state_topic =
    declare_parameter<std::string>("g1_joint_states_topic", "g1_joint_states");
  const auto left_ulh01_state_topic =
    declare_parameter<std::string>("left_ulh01_joint_states_topic", "left_ulh01_joint_states");
  const auto right_ulh01_state_topic =
    declare_parameter<std::string>("right_ulh01_joint_states_topic", "right_ulh01_joint_states");
  const auto g1_base_odom_topic =
    declare_parameter<std::string>("g1_base_odom_topic", "odom");
  const auto left_ulh01_base_odom_topic =
    declare_parameter<std::string>("left_ulh01_base_odom_topic", "left_ulh01_odom");
  const auto right_ulh01_base_odom_topic =
    declare_parameter<std::string>("right_ulh01_base_odom_topic", "right_ulh01_odom");
  const auto g1_centroidal_topic =
    declare_parameter<std::string>("g1_centroidal_states_topic", "G1CentroidalStates");
  const auto left_ulh01_centroidal_topic =
    declare_parameter<std::string>(
      "left_ulh01_centroidal_states_topic", "LeftULH01CentroidalStates");
  const auto right_ulh01_centroidal_topic =
    declare_parameter<std::string>(
      "right_ulh01_centroidal_states_topic", "RightULH01CentroidalStates");
  const auto g1_centroidal_marker_topic =
    declare_parameter<std::string>("g1_centroidal_marker_topic", "G1CentroidalMarkers");
  const auto left_ulh01_centroidal_marker_topic =
    declare_parameter<std::string>(
      "left_ulh01_centroidal_marker_topic", "LeftULH01CentroidalMarkers");
  const auto right_ulh01_centroidal_marker_topic =
    declare_parameter<std::string>(
      "right_ulh01_centroidal_marker_topic", "RightULH01CentroidalMarkers");
  const auto ankle_roll_torque_topic =
    declare_parameter<std::string>("ankle_roll_torque_topic", "joint_cmd_torque");
  const auto dynamics_solution_topic =
    declare_parameter<std::string>("ankle_dynamics_qp_solution_topic", "AnkleDynamicsQPSolution");
  const auto labeled_dynamics_solution_topic =
    declare_parameter<std::string>(
      "labeled_ankle_dynamics_qp_solution_topic", "LabeledAnkleDynamicsQPSolution");
  const auto desired_base_velocity_topic =
    declare_parameter<std::string>("desired_base_velocity_topic", "desired_g1_base_velocity");
  centroidal_frame_id_ = declare_parameter<std::string>("centroidal_frame_id", "world");
  if (centroidal_frame_id_.empty()) {
    centroidal_frame_id_ = "world";
    RCLCPP_WARN(
      get_logger(),
      "centroidal_frame_id was empty; falling back to '%s'",
      centroidal_frame_id_.c_str());
  }
  const auto centroidal_publish_rate_hz = declare_parameter<double>(
    "centroidal_publish_rate_hz", kDefaultCentroidalPublishRateHz);
  const auto dynamics_qp_solve_rate_hz = declare_parameter<double>(
    "dynamics_qp_solve_rate_hz",
    config.control_rate_hz > 0.0 ? config.control_rate_hz : kDefaultDynamicsQPSolveRateHz);

  ankle_roll_torque_pub_ = create_publisher<JointState>(ankle_roll_torque_topic, 10);
  dynamics_solution_pub_ = create_publisher<CentroidalState>(dynamics_solution_topic, 10);
  labeled_dynamics_solution_pub_ =
    create_publisher<LabeledDynamicsSolution>(labeled_dynamics_solution_topic, 10);
  g1_centroidal_pub_ = create_publisher<CentroidalState>(g1_centroidal_topic, 10);
  left_ulh01_centroidal_pub_ =
    create_publisher<CentroidalState>(left_ulh01_centroidal_topic, 10);
  right_ulh01_centroidal_pub_ =
    create_publisher<CentroidalState>(right_ulh01_centroidal_topic, 10);
  g1_centroidal_marker_pub_ =
    create_publisher<CentroidalMarkerArray>(g1_centroidal_marker_topic, 10);
  left_ulh01_centroidal_marker_pub_ =
    create_publisher<CentroidalMarkerArray>(left_ulh01_centroidal_marker_topic, 10);
  right_ulh01_centroidal_marker_pub_ =
    create_publisher<CentroidalMarkerArray>(right_ulh01_centroidal_marker_topic, 10);

  g1_state_sub_ = create_subscription<JointState>(
    g1_state_topic, 10,
    [this](JointState::SharedPtr message) { handleG1JointState(message); });
  left_ulh01_state_sub_ = create_subscription<JointState>(
    left_ulh01_state_topic, 10,
    [this](JointState::SharedPtr message) { handleLeftUlh01JointState(message); });
  right_ulh01_state_sub_ = create_subscription<JointState>(
    right_ulh01_state_topic, 10,
    [this](JointState::SharedPtr message) { handleRightUlh01JointState(message); });
  g1_base_odom_sub_ = create_subscription<Odometry>(
    g1_base_odom_topic, 10,
    [this](Odometry::SharedPtr message) { handleG1BaseOdometry(message); });
  left_ulh01_base_odom_sub_ = create_subscription<Odometry>(
    left_ulh01_base_odom_topic, 10,
    [this](Odometry::SharedPtr message) { handleLeftUlh01BaseOdometry(message); });
  right_ulh01_base_odom_sub_ = create_subscription<Odometry>(
    right_ulh01_base_odom_topic, 10,
    [this](Odometry::SharedPtr message) { handleRightUlh01BaseOdometry(message); });
  desired_base_velocity_sub_ = create_subscription<TwistStamped>(
    desired_base_velocity_topic, 10,
    [this](TwistStamped::SharedPtr message) { handleDesiredBaseVelocity(message); });

  const auto solve_period = std::chrono::duration<double>(
    1.0 / std::max(dynamics_qp_solve_rate_hz, std::numeric_limits<double>::epsilon()));
  dynamics_qp_timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(solve_period),
    [this]() { solveAndPublishAnkleRollTorque(); });

  const auto publish_period = std::chrono::duration<double>(
    1.0 / std::max(centroidal_publish_rate_hz, std::numeric_limits<double>::epsilon()));
  centroidal_publish_timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(publish_period),
    [this]() { publishCentroidalStates(); });

  RCLCPP_INFO(
    get_logger(),
    "AnkleDynamicsQP publishes ankle roll torque for '%s' and '%s' on '%s' at %.1f Hz",
    kLeftAnkleRollJoint,
    kRightAnkleRollJoint,
    ankle_roll_torque_topic.c_str(),
    dynamics_qp_solve_rate_hz);
  RCLCPP_INFO(
    get_logger(),
    "Centroidal markers: G1 topic '%s', left ULH01 topic '%s', right ULH01 topic '%s', frame '%s'",
    g1_centroidal_marker_topic.c_str(),
    left_ulh01_centroidal_marker_topic.c_str(),
    right_ulh01_centroidal_marker_topic.c_str(),
    centroidal_frame_id_.c_str());
}

AnkleDynamicsQPROS::JointIndexMap AnkleDynamicsQPROS::makeJointIndexMap(
  const pinocchio::Model & model)
{
  JointIndexMap joint_index;
  for (pinocchio::JointIndex joint_id = 1; joint_id < model.names.size(); ++joint_id) {
    joint_index.emplace(
      model.names[joint_id],
      JointIndex{
        model.idx_qs[joint_id],
        model.nqs[joint_id],
        model.idx_vs[joint_id],
        model.nvs[joint_id]});
  }
  return joint_index;
}

bool AnkleDynamicsQPROS::applyJointState(
  const pinocchio::Model &,
  const JointIndexMap & joint_index,
  const JointState & message,
  Eigen::VectorXd & q,
  Eigen::VectorXd & v)
{
  bool applied_any = false;
  for (std::size_t i = 0; i < message.name.size(); ++i) {
    const auto joint = joint_index.find(message.name[i]);
    if (joint == joint_index.end()) {
      continue;
    }

    const auto & index = joint->second;
    if (finiteAt(message.position, i)) {
      const double position = message.position[i];
      if (index.nq == 1) {
        q[index.idx_q] = position;
        applied_any = true;
      } else if (index.nq == 2) {
        q[index.idx_q] = std::cos(position);
        q[index.idx_q + 1] = std::sin(position);
        applied_any = true;
      }
    }
    if (finiteAt(message.velocity, i) && index.nv == 1) {
      v[index.idx_v] = message.velocity[i];
      applied_any = true;
    }
  }
  return applied_any;
}

bool AnkleDynamicsQPROS::applyBaseOdometry(
  const Odometry & message,
  Eigen::VectorXd & q,
  Eigen::VectorXd & v)
{
  if (q.size() < 7 || v.size() < 6) {
    return false;
  }

  q[0] = message.pose.pose.position.x;
  q[1] = message.pose.pose.position.y;
  q[2] = message.pose.pose.position.z;
  q[3] = message.pose.pose.orientation.x;
  q[4] = message.pose.pose.orientation.y;
  q[5] = message.pose.pose.orientation.z;
  q[6] = message.pose.pose.orientation.w;

  Eigen::Quaterniond world_to_base(
    message.pose.pose.orientation.w,
    message.pose.pose.orientation.x,
    message.pose.pose.orientation.y,
    message.pose.pose.orientation.z);
  if (world_to_base.norm() <= std::numeric_limits<double>::epsilon()) {
    world_to_base.setIdentity();
  } else {
    world_to_base.normalize();
  }

  const Eigen::Vector3d linear_world_aligned(
    message.twist.twist.linear.x,
    message.twist.twist.linear.y,
    message.twist.twist.linear.z);
  const Eigen::Vector3d angular_world_aligned(
    message.twist.twist.angular.x,
    message.twist.twist.angular.y,
    message.twist.twist.angular.z);
  const Eigen::Vector3d linear_local = world_to_base.conjugate() * linear_world_aligned;
  const Eigen::Vector3d angular_local = world_to_base.conjugate() * angular_world_aligned;

  v[0] = linear_local.x();
  v[1] = linear_local.y();
  v[2] = linear_local.z();
  v[3] = angular_local.x();
  v[4] = angular_local.y();
  v[5] = angular_local.z();
  return true;
}

AnkleDynamicsQPROS::CentroidalInfo AnkleDynamicsQPROS::centroidalInfo(
  const pinocchio::Model & model,
  const pinocchio::Data & data)
{
  (void)model;
  const auto & composite_inertia = data.oYcrb[0];
  const double mass = std::max(composite_inertia.mass(), std::numeric_limits<double>::epsilon());
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> inertia_solver(
    composite_inertia.inertia().matrix());
  const Eigen::Vector3d principal_moments = inertia_solver.eigenvalues();

  const double i_x = principal_moments.x();
  const double i_y = principal_moments.y();
  const double i_z = principal_moments.z();
  const double scale = 5.0 / (2.0 * mass);

  CentroidalInfo info;
  info.radii = Eigen::Vector3d(
    nonNegativeSqrt(scale * (i_y + i_z - i_x)),
    nonNegativeSqrt(scale * (i_x + i_z - i_y)),
    nonNegativeSqrt(scale * (i_x + i_y - i_z)));
  info.com = data.com[0];
  info.orientation = Eigen::Quaterniond(rightHandedBasis(inertia_solver.eigenvectors()));
  info.orientation.normalize();
  return info;
}

AnkleDynamicsQPROS::CentroidalState AnkleDynamicsQPROS::centroidalStateMessage(
  const CentroidalInfo & info)
{
  CentroidalState message;
  message.data = {
    info.radii.x(),
    info.radii.y(),
    info.radii.z(),
    info.com.x(),
    info.com.y(),
    info.com.z()};
  return message;
}

AnkleDynamicsQPROS::CentroidalState AnkleDynamicsQPROS::dynamicsSolutionMessage(
  const AnkleDynamicsQP::Result & result)
{
  CentroidalState message;
  message.data = {
    result.left_force.x(),
    result.left_force.y(),
    result.left_force.z(),
    result.left_roll_moment,
    result.right_force.x(),
    result.right_force.y(),
    result.right_force.z(),
    result.right_roll_moment,
    result.left_ankle_roll_torque,
    result.right_ankle_roll_torque,
    result.max_friction_cone_violation};
  message.layout.dim.resize(1);
  message.layout.dim[0].label = kDynamicsSolutionLayoutLabel;
  message.layout.dim[0].size = message.data.size();
  message.layout.dim[0].stride = message.data.size();
  message.layout.data_offset = 0;
  return message;
}

AnkleDynamicsQPROS::LabeledDynamicsSolution
AnkleDynamicsQPROS::labeledDynamicsSolutionMessage(
  const AnkleDynamicsQP::Result & result,
  const builtin_interfaces::msg::Time & stamp)
{
  LabeledDynamicsSolution message;
  message.header.stamp = stamp;

  auto & status = message.status.emplace_back();
  status.name = "ankle_dynamics_qp_solution";
  status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
  status.message = result.status;

  const auto add_value = [&status](const std::string & label, const double value) {
    auto & key_value = status.values.emplace_back();
    key_value.key = label;
    key_value.value = std::to_string(value);
  };

  add_value("left_Fx", result.left_force.x());
  add_value("left_Fy", result.left_force.y());
  add_value("left_Fz", result.left_force.z());
  add_value("left_M_roll", result.left_roll_moment);
  add_value("right_Fx", result.right_force.x());
  add_value("right_Fy", result.right_force.y());
  add_value("right_Fz", result.right_force.z());
  add_value("right_M_roll", result.right_roll_moment);
  add_value("left_tau_roll", result.left_ankle_roll_torque);
  add_value("right_tau_roll", result.right_ankle_roll_torque);
  add_value("max_friction_cone_violation", result.max_friction_cone_violation);
  return message;
}

AnkleDynamicsQPROS::CentroidalMarkerArray AnkleDynamicsQPROS::centroidalMarkerMessage(
  const CentroidalInfo & info,
  const std::string & marker_namespace,
  const builtin_interfaces::msg::Time & stamp)
{
  CentroidalMarkerArray message;
  const std::string frame_id = centroidal_frame_id_.empty() ? "world" : centroidal_frame_id_;
  auto & ellipsoid = message.markers.emplace_back();
  ellipsoid.header.frame_id = frame_id;
  ellipsoid.header.stamp = stamp;
  ellipsoid.ns = marker_namespace;
  ellipsoid.id = 0;
  ellipsoid.type = visualization_msgs::msg::Marker::SPHERE;
  ellipsoid.action = visualization_msgs::msg::Marker::ADD;
  ellipsoid.pose.position.x = info.com.x();
  ellipsoid.pose.position.y = info.com.y();
  ellipsoid.pose.position.z = info.com.z();
  ellipsoid.pose.orientation.x = info.orientation.x();
  ellipsoid.pose.orientation.y = info.orientation.y();
  ellipsoid.pose.orientation.z = info.orientation.z();
  ellipsoid.pose.orientation.w = info.orientation.w();
  ellipsoid.scale.x = std::max(kCentroidalMarkerScale * 2.0 * info.radii.x(), 2.0e-4);
  ellipsoid.scale.y = std::max(kCentroidalMarkerScale * 2.0 * info.radii.y(), 2.0e-4);
  ellipsoid.scale.z = std::max(kCentroidalMarkerScale * 2.0 * info.radii.z(), 2.0e-4);
  ellipsoid.color.r = marker_namespace == "g1_centroidal" ? 0.1F : 0.95F;
  ellipsoid.color.g = marker_namespace == "right_ulh01_centroidal" ? 0.75F : 0.35F;
  ellipsoid.color.b = marker_namespace == "g1_centroidal" ? 0.95F : 0.05F;
  ellipsoid.color.a = 0.32F;

  auto & com = message.markers.emplace_back();
  com = ellipsoid;
  com.header.frame_id = frame_id;
  com.id = 1;
  com.type = visualization_msgs::msg::Marker::SPHERE;
  com.pose.orientation.x = 0.0;
  com.pose.orientation.y = 0.0;
  com.pose.orientation.z = 0.0;
  com.pose.orientation.w = 1.0;
  com.scale.x = kCentroidalMarkerScale * 0.05;
  com.scale.y = kCentroidalMarkerScale * 0.05;
  com.scale.z = kCentroidalMarkerScale * 0.05;
  com.color.a = 1.0F;
  return message;
}

void AnkleDynamicsQPROS::handleG1JointState(const JointState::SharedPtr message)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!applyJointState(g1Model(), g1_joint_index_, *message, g1_q_, g1_v_)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "G1 joint state did not contain any Pinocchio model joints");
    return;
  }

  updateG1StateFromBuffers();
  latest_g1_stamp_ = message->header.stamp;
  latest_g1_stamp_valid_ = message->header.stamp.sec != 0 || message->header.stamp.nanosec != 0;
  has_g1_state_.store(true, std::memory_order_release);
}

void AnkleDynamicsQPROS::handleLeftUlh01JointState(const JointState::SharedPtr message)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!applyJointState(
      leftUlh01Model(), left_ulh01_joint_index_, *message, left_ulh01_q_, left_ulh01_v_))
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Left ULH01 joint state did not contain any Pinocchio model joints");
    return;
  }

  updateLeftUlh01StateFromBuffers();
  latest_left_ulh01_stamp_ = message->header.stamp;
  latest_left_ulh01_stamp_valid_ =
    message->header.stamp.sec != 0 || message->header.stamp.nanosec != 0;
  has_left_ulh01_state_.store(true, std::memory_order_release);
}

void AnkleDynamicsQPROS::handleRightUlh01JointState(const JointState::SharedPtr message)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!applyJointState(
      rightUlh01Model(), right_ulh01_joint_index_, *message, right_ulh01_q_, right_ulh01_v_))
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Right ULH01 joint state did not contain any Pinocchio model joints");
    return;
  }

  updateRightUlh01StateFromBuffers();
  latest_right_ulh01_stamp_ = message->header.stamp;
  latest_right_ulh01_stamp_valid_ =
    message->header.stamp.sec != 0 || message->header.stamp.nanosec != 0;
  has_right_ulh01_state_.store(true, std::memory_order_release);
}

void AnkleDynamicsQPROS::handleG1BaseOdometry(const Odometry::SharedPtr message)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!applyBaseOdometry(*message, g1_q_, g1_v_)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "G1 Pinocchio model does not have a free-flyer root for base odometry");
    return;
  }
  updateG1StateFromBuffers();
}

void AnkleDynamicsQPROS::handleLeftUlh01BaseOdometry(const Odometry::SharedPtr message)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!applyBaseOdometry(*message, left_ulh01_q_, left_ulh01_v_)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Left ULH01 Pinocchio model does not have a free-flyer root for base odometry");
    return;
  }
  updateLeftUlh01StateFromBuffers();
}

void AnkleDynamicsQPROS::handleRightUlh01BaseOdometry(const Odometry::SharedPtr message)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!applyBaseOdometry(*message, right_ulh01_q_, right_ulh01_v_)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Right ULH01 Pinocchio model does not have a free-flyer root for base odometry");
    return;
  }
  updateRightUlh01StateFromBuffers();
}

void AnkleDynamicsQPROS::handleDesiredBaseVelocity(const TwistStamped::SharedPtr message)
{
  const Eigen::Vector3d desired_velocity(
    message->twist.linear.x,
    message->twist.linear.y,
    message->twist.linear.z);
  if (!desired_velocity.allFinite()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Ignoring desired base velocity with non-finite values");
    return;
  }

  std::lock_guard<std::mutex> lock(command_mutex_);
  desired_base_velocity_world_aligned_ = desired_velocity;
}

void AnkleDynamicsQPROS::updateG1StateFromBuffers()
{
  updateG1State(g1_q_, g1_v_);
}

void AnkleDynamicsQPROS::updateLeftUlh01StateFromBuffers()
{
  updateLeftUlh01State(left_ulh01_q_, left_ulh01_v_);
}

void AnkleDynamicsQPROS::updateRightUlh01StateFromBuffers()
{
  updateRightUlh01State(right_ulh01_q_, right_ulh01_v_);
}

void AnkleDynamicsQPROS::solveAndPublishAnkleRollTorque()
{
  if (
    !has_g1_state_.load(std::memory_order_acquire) ||
    !has_left_ulh01_state_.load(std::memory_order_acquire) ||
    !has_right_ulh01_state_.load(std::memory_order_acquire))
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Waiting for G1 and both ULH01 states before solving ankle dynamics QP");
    return;
  }

  Eigen::Vector3d desired_velocity;
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    desired_velocity = desired_base_velocity_world_aligned_;
  }

  AnkleDynamicsQP::Result result;
  try {
    result = solveDynamicsQP(desired_velocity);
  } catch (const std::exception & error) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Ankle dynamics QP solve skipped: %s",
      error.what());
    return;
  }

  if (!result.success) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Ankle dynamics QP did not solve successfully, status %s",
      result.status.c_str());
    return;
  }

  JointState command;
  command.header.stamp = now();
  command.name = {kLeftAnkleRollJoint, kRightAnkleRollJoint};
  command.effort = {-1*result.left_ankle_roll_torque, -1*result.right_ankle_roll_torque};
  ankle_roll_torque_pub_->publish(std::move(command));
  const auto stamp = now();
  dynamics_solution_pub_->publish(dynamicsSolutionMessage(result));
  labeled_dynamics_solution_pub_->publish(labeledDynamicsSolutionMessage(result, stamp));
}

void AnkleDynamicsQPROS::publishCentroidalStates()
{
  bool publish_g1 = has_g1_state_.load(std::memory_order_acquire);
  if (publish_g1) {
    builtin_interfaces::msg::Time stamp;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      publish_g1 = latest_g1_stamp_valid_;
      stamp = latest_g1_stamp_;
    }
    if (publish_g1) {
      const auto info = withG1PinocchioData(
        [](const pinocchio::Model & model, const pinocchio::Data & data) {
          return centroidalInfo(model, data);
        });
      g1_centroidal_pub_->publish(centroidalStateMessage(info));
      g1_centroidal_marker_pub_->publish(centroidalMarkerMessage(info, "g1_centroidal", stamp));
    }
  }

  bool publish_left_ulh01 = has_left_ulh01_state_.load(std::memory_order_acquire);
  if (publish_left_ulh01) {
    builtin_interfaces::msg::Time stamp;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      publish_left_ulh01 = latest_left_ulh01_stamp_valid_;
      stamp = latest_left_ulh01_stamp_;
    }
    if (publish_left_ulh01) {
      const auto info = withLeftUlh01PinocchioData(
        [](const pinocchio::Model & model, const pinocchio::Data & data) {
          return centroidalInfo(model, data);
        });
      left_ulh01_centroidal_pub_->publish(centroidalStateMessage(info));
      left_ulh01_centroidal_marker_pub_->publish(
        centroidalMarkerMessage(info, "left_ulh01_centroidal", stamp));
    }
  }

  bool publish_right_ulh01 = has_right_ulh01_state_.load(std::memory_order_acquire);
  if (publish_right_ulh01) {
    builtin_interfaces::msg::Time stamp;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      publish_right_ulh01 = latest_right_ulh01_stamp_valid_;
      stamp = latest_right_ulh01_stamp_;
    }
    if (publish_right_ulh01) {
      const auto info = withRightUlh01PinocchioData(
        [](const pinocchio::Model & model, const pinocchio::Data & data) {
          return centroidalInfo(model, data);
        });
      right_ulh01_centroidal_pub_->publish(centroidalStateMessage(info));
      right_ulh01_centroidal_marker_pub_->publish(
        centroidalMarkerMessage(info, "right_ulh01_centroidal", stamp));
    }
  }
}

}  // namespace ulh_low_level_controller
