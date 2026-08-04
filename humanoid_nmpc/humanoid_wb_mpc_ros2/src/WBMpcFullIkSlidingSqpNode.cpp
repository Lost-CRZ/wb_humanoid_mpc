#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include <ocs2_ros2_interfaces/mpc/MPC_ROS_Interface.h>
#include <ocs2_sqp/SqpMpc.h>

#include <full_ik_solver/config/full_ik_config_loader.hpp>
#include <full_ik_solver/input/pico_button_receiver.hpp>
#include <humanoid_common_mpc/common/Types.h>
#include <humanoid_common_mpc/gait/GaitSchedule.h>
#include <humanoid_common_mpc/swing_foot_planner/SwingTrajectoryPlanner.h>
#include <humanoid_wb_mpc/WBMpcSlidingContactInterface.h>
#include <ik_wb_mpc/BufferedIkWbMpcReferenceManager.h>
#include <ik_wb_mpc/FullIkBufferedReference.h>

using namespace ocs2;
using namespace ocs2::humanoid;
using namespace ocs2::humanoid::ik_wb_mpc;

namespace {

Eigen::Affine3d transformMsgToEigen(const geometry_msgs::msg::TransformStamped& msg) {
  Eigen::Affine3d output = Eigen::Affine3d::Identity();
  output.translation() = Eigen::Vector3d(msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z);

  Eigen::Quaterniond rotation(msg.transform.rotation.w, msg.transform.rotation.x, msg.transform.rotation.y, msg.transform.rotation.z);
  if (rotation.norm() < 1.0e-9) {
    rotation = Eigen::Quaterniond::Identity();
  }
  output.linear() = rotation.normalized().toRotationMatrix();
  return output;
}

template <typename T>
T declareAndGet(rclcpp::Node& node, const std::string& name, const T& defaultValue) {
  node.declare_parameter<T>(name, defaultValue);
  return node.get_parameter(name).get_value<T>();
}

int declaredAxis(rclcpp::Node& node, const std::string& name, int defaultValue) {
  const int64_t value = declareAndGet<int64_t>(node, name, defaultValue);
  return static_cast<int>(value);
}

double axisValue(const sensor_msgs::msg::Joy& joy, int axisIndex) {
  if (axisIndex < 0 || static_cast<size_t>(axisIndex) >= joy.axes.size()) {
    return 0.0;
  }
  return static_cast<double>(joy.axes[static_cast<size_t>(axisIndex)]);
}

double deadbandAxis(double value, double deadband) {
  if (std::abs(value) <= deadband) {
    return 0.0;
  }
  return value;
}

std::unordered_map<std::string, double> mpcInitialJointMap(const vector_t& initialState, const std::vector<std::string>& mpcJointNames) {
  std::unordered_map<std::string, double> values;
  values.reserve(mpcJointNames.size());

  const Eigen::Index jointStart = 6;
  for (size_t i = 0; i < mpcJointNames.size(); ++i) {
    const Eigen::Index stateIndex = jointStart + static_cast<Eigen::Index>(i);
    if (stateIndex < initialState.size()) {
      values[mpcJointNames[i]] = initialState[stateIndex];
    }
  }
  return values;
}

void syncNamedJointValues(const std::vector<std::string>& names,
                          const std::unordered_map<std::string, double>& values,
                          std::vector<double>& output) {
  if (output.size() != names.size()) {
    output.assign(names.size(), 0.0);
  }

  for (size_t i = 0; i < names.size(); ++i) {
    const std::unordered_map<std::string, double>::const_iterator valueIt = values.find(names[i]);
    if (valueIt != values.end()) {
      output[i] = valueIt->second;
    }
  }
}

void alignFullIkConfigWithMpcInitialState(full_ik_solver::FullIkConfig& fullIkConfig,
                                         const vector_t& initialState,
                                         const std::vector<std::string>& mpcJointNames) {
  if (initialState.size() > 2) {
    fullIkConfig.initial_base_height = initialState(2);
  }

  const std::unordered_map<std::string, double> initialJointValues = mpcInitialJointMap(initialState, mpcJointNames);
  for (const full_ik_solver::Side side : full_ik_solver::allSides()) {
    syncNamedJointValues(fullIkConfig.legParams(side).joint_names, initialJointValues, fullIkConfig.initialLegPositions(side));
  }
}

geometry_msgs::msg::Pose eigenToPoseMsg(const Eigen::Affine3d& transform) {
  geometry_msgs::msg::Pose pose;
  pose.position.x = transform.translation().x();
  pose.position.y = transform.translation().y();
  pose.position.z = transform.translation().z();

  Eigen::Quaterniond quaternion(transform.linear());
  quaternion.normalize();
  pose.orientation.w = quaternion.w();
  pose.orientation.x = quaternion.x();
  pose.orientation.y = quaternion.y();
  pose.orientation.z = quaternion.z();
  return pose;
}

struct PicoTargetSnapshot {
  full_ik_solver::OptionalPoseSet hand;
  full_ik_solver::OptionalPoseSet elbow;
  full_ik_solver::OptionalPoseSet handForIk;
  full_ik_solver::OptionalPoseSet elbowForIk;
};

}  // namespace

// PicoTargetVisualizer publishes the exact TF targets consumed by IK.
//
// Input:
// - Target poses resolved in the configured full-IK world frame.
//
// Output:
// - RViz MarkerArray with hand spheres, elbow spheres, and hand orientation arrows.
//
// Main API:
// - publish(): draw present targets and delete stale markers when a TF is absent.
class PicoTargetVisualizer final {
 public:
  PicoTargetVisualizer(rclcpp::Node& node, const std::string& worldFrame)
      : node_(node),
        worldFrame_(worldFrame) {
    markerPublisher_ = node_.create_publisher<visualization_msgs::msg::MarkerArray>("full_ik/pico_target_markers", 10);
  }

  void publish(const PicoTargetSnapshot& targets, const rclcpp::Time& stamp) const {
    visualization_msgs::msg::MarkerArray markers;

    for (const full_ik_solver::Side side : full_ik_solver::allSides()) {
      appendPoseMarkers(markers, targets.hand[full_ik_solver::sideIndex(side)], side, true, stamp);
      appendPoseMarkers(markers, targets.elbow[full_ik_solver::sideIndex(side)], side, false, stamp);
    }

    markerPublisher_->publish(markers);
  }

 private:
  enum class TargetKind : int {
    Hand = 0,
    Elbow = 10,
    HandArrow = 20,
  };

  void appendPoseMarkers(visualization_msgs::msg::MarkerArray& markers,
                         const std::optional<Eigen::Affine3d>& target,
                         full_ik_solver::Side side,
                         bool includeArrow,
                         const rclcpp::Time& stamp) const {
    const int sideOffset = static_cast<int>(full_ik_solver::sideIndex(side));
    const int sphereBase = includeArrow ? static_cast<int>(TargetKind::Hand) : static_cast<int>(TargetKind::Elbow);

    visualization_msgs::msg::Marker sphere = makeBaseMarker(sphereBase + sideOffset, includeArrow ? "pico_hand_target" : "pico_elbow_target", stamp);
    sphere.type = visualization_msgs::msg::Marker::SPHERE;
    sphere.scale.x = includeArrow ? 0.055 : 0.04;
    sphere.scale.y = includeArrow ? 0.055 : 0.04;
    sphere.scale.z = includeArrow ? 0.055 : 0.04;
    setSideColor(sphere, side, includeArrow);

    if (target.has_value()) {
      sphere.action = visualization_msgs::msg::Marker::ADD;
      sphere.pose = eigenToPoseMsg(target.value());
    } else {
      sphere.action = visualization_msgs::msg::Marker::DELETE;
    }
    markers.markers.push_back(sphere);

    if (!includeArrow) {
      return;
    }

    visualization_msgs::msg::Marker arrow = makeBaseMarker(static_cast<int>(TargetKind::HandArrow) + sideOffset, "pico_hand_axis", stamp);
    arrow.type = visualization_msgs::msg::Marker::ARROW;
    arrow.scale.x = 0.12;
    arrow.scale.y = 0.018;
    arrow.scale.z = 0.018;
    setSideColor(arrow, side, true);

    if (target.has_value()) {
      arrow.action = visualization_msgs::msg::Marker::ADD;
      arrow.pose = eigenToPoseMsg(target.value());
    } else {
      arrow.action = visualization_msgs::msg::Marker::DELETE;
    }
    markers.markers.push_back(arrow);
  }

  visualization_msgs::msg::Marker makeBaseMarker(int id, const std::string& ns, const rclcpp::Time& stamp) const {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = worldFrame_;
    marker.header.stamp = stamp;
    marker.ns = ns;
    marker.id = id;
    marker.lifetime = rclcpp::Duration::from_seconds(0.25);
    marker.pose.orientation.w = 1.0;
    return marker;
  }

  static void setSideColor(visualization_msgs::msg::Marker& marker, full_ik_solver::Side side, bool strong) {
    marker.color.a = strong ? 0.9F : 0.65F;
    if (side == full_ik_solver::Side::Left) {
      marker.color.r = 0.1F;
      marker.color.g = 0.75F;
      marker.color.b = strong ? 0.95F : 0.55F;
    } else {
      marker.color.r = 0.95F;
      marker.color.g = 0.55F;
      marker.color.b = 0.1F;
    }
  }

  rclcpp::Node& node_;
  std::string worldFrame_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markerPublisher_;
};

// PicoInputMonitor centralizes normal Pico transport and command diagnostics.
//
// Input:
// - Joy callback timestamps, latched posture commands, target TF snapshot, and
//   joystick-derived base velocity command.
//
// Output:
// - One event print for each consumed posture command and one throttled health
//   line for the whole Pico pipeline.
//
// Main API:
// - recordJoy() is called by the Joy callback.
// - printCommandEvent() reports semantic posture commands.
// - printHealth() reports transport freshness without echoing raw button state.
class PicoInputMonitor final {
 public:
  PicoInputMonitor(rclcpp::Node& node, std::string joyTopic, bool enabled)
      : node_(node),
        joyTopic_(std::move(joyTopic)),
        enabled_(enabled) {
  }

  void recordJoy(const rclcpp::Time& stamp, const sensor_msgs::msg::Joy& joy) {
    if (!enabled_) {
      return;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    lastJoyTime_ = stamp;
    axisCount_ = joy.axes.size();
    buttonCount_ = joy.buttons.size();
    for (size_t i = 0; i < rawAxes_.size(); ++i) {
      rawAxes_[i] = axisValue(joy, static_cast<int>(i));
    }
    receivedJoy_ = true;
    ++joyCount_;
  }

  void printCommandEvent(const full_ik_solver::PicoPostureButtons& buttons, const vector4_t& baseCommand) const {
    if (!enabled_) {
      return;
    }
    if (!full_ik_solver::hasPostureCommand(buttons)) {
      return;
    }

    RCLCPP_INFO(node_.get_logger(), "pico posture cmd: %s; base_cmd vx=%.3f vy=%.3f wz=%.3f",
                full_ik_solver::postureCommandText(buttons).c_str(), baseCommand(0), baseCommand(1), baseCommand(3));
  }

  void printHealth(const PicoTargetSnapshot& targets, const vector4_t& baseCommand) const {
    if (!enabled_) {
      return;
    }

    const rclcpp::Time now = node_.now();

    bool receivedJoy = false;
    double joyAge = 0.0;
    size_t joyCount = 0;
    size_t axisCount = 0;
    size_t buttonCount = 0;
    std::array<double, 4> rawAxes{};
    {
      std::lock_guard<std::mutex> lock(mutex_);
      receivedJoy = receivedJoy_;
      joyAge = receivedJoy_ ? (now - lastJoyTime_).seconds() : -1.0;
      joyCount = joyCount_;
      axisCount = axisCount_;
      buttonCount = buttonCount_;
      rawAxes = rawAxes_;
    }

    if (!receivedJoy) {
      RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000, "pico pipeline: no Joy received on %s",
                           joyTopic_.c_str());
      return;
    }

    RCLCPP_INFO_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
                         "pico pipeline: joy_age=%.3fs count=%zu axes=%zu buttons=%zu raw_axes=(%.3f, %.3f, %.3f, %.3f) "
                         "hand_tf=%zu/2 elbow_tf=%zu/2 base_cmd=(%.3f, %.3f, %.3f)",
                         joyAge, joyCount, axisCount, buttonCount, rawAxes[0], rawAxes[1], rawAxes[2], rawAxes[3],
                         countTargets(targets.hand), countTargets(targets.elbow), baseCommand(0), baseCommand(1), baseCommand(3));
  }

 private:
  static size_t countTargets(const full_ik_solver::OptionalPoseSet& targets) {
    size_t count = 0;
    for (const std::optional<Eigen::Affine3d>& target : targets) {
      if (target.has_value()) {
        ++count;
      }
    }
    return count;
  }

  rclcpp::Node& node_;
  std::string joyTopic_;
  bool enabled_ = false;

  mutable std::mutex mutex_;
  rclcpp::Time lastJoyTime_;
  size_t joyCount_ = 0;
  size_t axisCount_ = 0;
  size_t buttonCount_ = 0;
  std::array<double, 4> rawAxes_{};
  bool receivedJoy_ = false;
};

// FullIkMpcRosInputBridge owns ROS transport for the buffered full-IK reference.
//
// Input:
// - Joy buttons/axes, joint states, and configured hand/elbow TF targets.
//
// Output:
// - FullIkPicoCommand snapshots pushed into FullIkBufferedReference at the
//   configured Pico input rate.
//
// Main public API:
// - Constructor wires subscriptions and timer.
//
// Target/core function:
// - snapshotAndPush() converts ROS input into one typed command while keeping
//   ROS callbacks free of solver and MPC logic.
class FullIkMpcRosInputBridge final {
 public:
  FullIkMpcRosInputBridge(rclcpp::Node& node,
                          const full_ik_solver::FullIkConfig& fullIkConfig,
                          const FullIkBufferedReferenceConfig& referenceConfig,
                          const vector_t& initialState,
                          const std::vector<std::string>& mpcJointNames,
                          std::shared_ptr<FullIkBufferedReference> fullIkReferencePtr)
      : node_(node),
        fullIkConfig_(fullIkConfig),
        fullIkReferencePtr_(std::move(fullIkReferencePtr)),
        targetVisualizer_(node_, fullIkConfig_.world_frame),
        inputMonitor_(node_, fullIkConfig_.joy_topic, declareAndGet<bool>(node_, "pico_monitor.enabled", false)),
        tfBuffer_(node_.get_clock()),
        tfListener_(tfBuffer_) {
    if (fullIkReferencePtr_ == nullptr) {
      throw std::invalid_argument("FullIkMpcRosInputBridge requires a full IK reference");
    }

    declareVelocityParameters();
    initializeJointSeeds(initialState, mpcJointNames);

    joySub_ = node_.create_subscription<sensor_msgs::msg::Joy>(
        fullIkConfig_.joy_topic, 10, [this](const sensor_msgs::msg::Joy::SharedPtr msg) { handleJoy(msg); });
    jointStateSub_ = node_.create_subscription<sensor_msgs::msg::JointState>(
        fullIkConfig_.joint_state_topic, 10,
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) { handleJointState(msg); });

    timer_ = node_.create_wall_timer(std::chrono::duration<double>(1.0 / referenceConfig.picoInputHz),
                                     [this]() { snapshotAndPush(); });
  }

 private:
  struct VelocityAxisConfig {
    int vx = 0;
    int vy = 1;
    int height = 2;
    int yaw = 3;
    vector4_t scale = vector4_t::Ones();
    double deadband = 0.08;
  };

  // --------------------------------------------------------------------------
  // ROS Input Callbacks
  // --------------------------------------------------------------------------

  void handleJoy(const sensor_msgs::msg::Joy::SharedPtr msg) {
    buttonReceiver_.updateFromJoy(*msg);

    {
      std::lock_guard<std::mutex> lock(inputMutex_);
      latestJoy_ = *msg;
      receivedJoy_ = true;
    }

    inputMonitor_.recordJoy(node_.now(), *msg);
  }

  void handleJointState(const sensor_msgs::msg::JointState::SharedPtr msg) {
    std::unordered_map<std::string, double> values;
    for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
      values[msg->name[i]] = msg->position[i];
    }

    std::lock_guard<std::mutex> lock(inputMutex_);
    for (const full_ik_solver::Side side : full_ik_solver::allSides()) {
      updateSubset(fullIkConfig_.legParams(side).joint_names, values, latestJointSeed_.leg(side));
      updateSubset(fullIkConfig_.armParams(side).joint_names, values, latestJointSeed_.arm(side));
    }
    lastJointStateTime_ = node_.now();
    receivedJointState_ = true;
  }

  // --------------------------------------------------------------------------
  // Timer Snapshot
  // --------------------------------------------------------------------------

  void snapshotAndPush() {
    const PicoTargetSnapshot targets = snapshotTargets();

    FullIkPicoCommand command;
    command.ikInput = snapshotIkInput(targets);
    command.baseVelocityCommand = snapshotBaseVelocityCommand();
    command.mpcTime = node_.now().seconds();
    command.valid = true;

    fullIkReferencePtr_->pushPicoCommand(command);
    targetVisualizer_.publish(targets, node_.now());
    inputMonitor_.printCommandEvent(command.ikInput.buttons, command.baseVelocityCommand);
    inputMonitor_.printHealth(targets, command.baseVelocityCommand);
  }

  full_ik_solver::FullIkInput snapshotIkInput(const PicoTargetSnapshot& targets) {
    full_ik_solver::FullIkInput input;
    {
      std::lock_guard<std::mutex> lock(inputMutex_);
      input.buttons = buttonReceiver_.consume();
      input.seed = latestJointSeed_;
    }

    for (const full_ik_solver::Side side : full_ik_solver::allSides()) {
      input.handTarget(side) = targets.handForIk[full_ik_solver::sideIndex(side)];
      input.elbowTarget(side) = targets.elbowForIk[full_ik_solver::sideIndex(side)];
    }
    input.targets_are_anchor_relative = fullIkConfig_.use_anchor_relative_targets && !fullIkConfig_.target_anchor_frame.empty();
    input.time = node_.now().seconds();
    return input;
  }

  vector4_t snapshotBaseVelocityCommand() const {
    std::lock_guard<std::mutex> lock(inputMutex_);
    if (!receivedJoy_) {
      return vector4_t::Zero();
    }

    vector4_t command = vector4_t::Zero();
    command(0) = velocityAxisConfig_.scale(0) * deadbandAxis(axisValue(latestJoy_, velocityAxisConfig_.vx), velocityAxisConfig_.deadband);
    command(1) = -velocityAxisConfig_.scale(1) * deadbandAxis(axisValue(latestJoy_, velocityAxisConfig_.vy), velocityAxisConfig_.deadband);
    command(2) = velocityAxisConfig_.scale(2) * deadbandAxis(axisValue(latestJoy_, velocityAxisConfig_.height), velocityAxisConfig_.deadband);
    command(3) = velocityAxisConfig_.scale(3) * deadbandAxis(axisValue(latestJoy_, velocityAxisConfig_.yaw), velocityAxisConfig_.deadband);
    return command;
  }

  // --------------------------------------------------------------------------
  // TF Targets
  // --------------------------------------------------------------------------

  PicoTargetSnapshot snapshotTargets() const {
    PicoTargetSnapshot targets;
    for (const full_ik_solver::Side side : full_ik_solver::allSides()) {
      const std::string& handFrame = fullIkConfig_.handTargetFrame(side);
      const std::string& elbowFrame = fullIkConfig_.elbowTargetFrame(side);
      targets.hand[full_ik_solver::sideIndex(side)] = lookupWorldVisibleTarget(handFrame);
      targets.elbow[full_ik_solver::sideIndex(side)] = lookupWorldVisibleTarget(elbowFrame);
      targets.handForIk[full_ik_solver::sideIndex(side)] = lookupIkTarget(handFrame);
      targets.elbowForIk[full_ik_solver::sideIndex(side)] = lookupIkTarget(elbowFrame);
    }
    return targets;
  }

  std::optional<Eigen::Affine3d> lookupWorldVisibleTarget(const std::string& frame) const {
    if (fullIkConfig_.use_anchor_relative_targets && !fullIkConfig_.target_anchor_frame.empty()) {
      const std::optional<Eigen::Affine3d> anchoredTarget = lookupWorldFromAnchorTarget(frame);
      if (anchoredTarget.has_value()) {
        return anchoredTarget;
      }
    }

    return lookupWorldTarget(frame);
  }

  std::optional<Eigen::Affine3d> lookupIkTarget(const std::string& frame) const {
    if (fullIkConfig_.use_anchor_relative_targets && !fullIkConfig_.target_anchor_frame.empty()) {
      return lookupAnchorTarget(frame);
    }
    return lookupWorldTarget(frame);
  }

  std::optional<Eigen::Affine3d> lookupWorldFromAnchorTarget(const std::string& frame) const {
    try {
      const std::optional<Eigen::Affine3d> anchorToTarget = lookupAnchorTarget(frame);
      if (!anchorToTarget.has_value()) {
        return std::nullopt;
      }

      const geometry_msgs::msg::TransformStamped worldToAnchor =
          tfBuffer_.lookupTransform(fullIkConfig_.world_frame, fullIkConfig_.target_anchor_frame, tf2::TimePointZero);
      if (!isFreshTransform(worldToAnchor)) {
        return std::nullopt;
      }

      return transformMsgToEigen(worldToAnchor) * anchorToTarget.value();
    } catch (const tf2::TransformException&) {
      return std::nullopt;
    }
  }

  std::optional<Eigen::Affine3d> lookupAnchorTarget(const std::string& frame) const {
    try {
      const geometry_msgs::msg::TransformStamped anchorToTarget =
          tfBuffer_.lookupTransform(fullIkConfig_.target_anchor_frame, frame, tf2::TimePointZero);
      if (!isFreshTransform(anchorToTarget)) {
        return std::nullopt;
      }
      return transformMsgToEigen(anchorToTarget);
    } catch (const tf2::TransformException&) {
      return std::nullopt;
    }
  }

  std::optional<Eigen::Affine3d> lookupWorldTarget(const std::string& frame) const {
    try {
      const geometry_msgs::msg::TransformStamped tf = tfBuffer_.lookupTransform(fullIkConfig_.world_frame, frame, tf2::TimePointZero);
      if (!isFreshTransform(tf)) {
        return std::nullopt;
      }
      return transformMsgToEigen(tf);
    } catch (const tf2::TransformException&) {
      return std::nullopt;
    }
  }

  bool isFreshTransform(const geometry_msgs::msg::TransformStamped& tf) const {
    if (tf.header.stamp.sec == 0 && tf.header.stamp.nanosec == 0) {
      return true;
    }
    return (node_.now() - rclcpp::Time(tf.header.stamp)).seconds() <= fullIkConfig_.target_timeout_s;
  }

  // --------------------------------------------------------------------------
  // Setup And Helpers
  // --------------------------------------------------------------------------

  void declareVelocityParameters() {
    velocityAxisConfig_.vx = declaredAxis(node_, "pico_velocity.axis.vx", velocityAxisConfig_.vx);
    velocityAxisConfig_.vy = declaredAxis(node_, "pico_velocity.axis.vy", velocityAxisConfig_.vy);
    velocityAxisConfig_.height = declaredAxis(node_, "pico_velocity.axis.height", velocityAxisConfig_.height);
    velocityAxisConfig_.yaw = declaredAxis(node_, "pico_velocity.axis.yaw", velocityAxisConfig_.yaw);
    velocityAxisConfig_.scale(0) = declareAndGet<double>(node_, "pico_velocity.scale.vx", 0.35);
    velocityAxisConfig_.scale(1) = declareAndGet<double>(node_, "pico_velocity.scale.vy", 0.35);
    velocityAxisConfig_.scale(2) = declareAndGet<double>(node_, "pico_velocity.scale.height", 0.0);
    velocityAxisConfig_.scale(3) = declareAndGet<double>(node_, "pico_velocity.scale.yaw", 0.8);
    velocityAxisConfig_.deadband = declareAndGet<double>(node_, "pico_velocity.deadband", velocityAxisConfig_.deadband);
  }

  void initializeJointSeeds(const vector_t& initialState, const std::vector<std::string>& mpcJointNames) {
    const std::unordered_map<std::string, double> initialJointValues = mpcInitialJointMap(initialState, mpcJointNames);

    for (const full_ik_solver::Side side : full_ik_solver::allSides()) {
      latestJointSeed_.leg(side) = fullIkConfig_.initialLegPositions(side);
      latestJointSeed_.arm(side).assign(fullIkConfig_.armParams(side).joint_names.size(), 0.0);
      updateSubset(fullIkConfig_.legParams(side).joint_names, initialJointValues, latestJointSeed_.leg(side));
      updateSubset(fullIkConfig_.armParams(side).joint_names, initialJointValues, latestJointSeed_.arm(side));
    }
  }

  void updateSubset(const std::vector<std::string>& names,
                    const std::unordered_map<std::string, double>& values,
                    std::vector<double>& output) const {
    if (output.size() != names.size()) {
      output.assign(names.size(), 0.0);
    }
    for (size_t i = 0; i < names.size(); ++i) {
      const std::unordered_map<std::string, double>::const_iterator it = values.find(names[i]);
      if (it != values.end()) {
        output[i] = it->second;
      }
    }
  }

  rclcpp::Node& node_;
  full_ik_solver::FullIkConfig fullIkConfig_;
  std::shared_ptr<FullIkBufferedReference> fullIkReferencePtr_;
  PicoTargetVisualizer targetVisualizer_;
  PicoInputMonitor inputMonitor_;

  mutable std::mutex inputMutex_;
  sensor_msgs::msg::Joy latestJoy_;
  full_ik_solver::JointState latestJointSeed_;
  rclcpp::Time lastJointStateTime_;
  bool receivedJoy_ = false;
  bool receivedJointState_ = false;

  VelocityAxisConfig velocityAxisConfig_;
  full_ik_solver::PicoButtonReceiver buttonReceiver_;

  mutable tf2_ros::Buffer tfBuffer_;
  tf2_ros::TransformListener tfListener_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joySub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr jointStateSub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

// ============================================================================
// Main Wiring
// ============================================================================

int main(int argc, char** argv) {
  const std::vector<std::string> programArgs = rclcpp::remove_ros_arguments(argc, argv);
  if (programArgs.size() < 6) {
    throw std::runtime_error("No robot name, config file, target command file, description file, or gait file specified. Aborting.");
  }

  const std::string robotName(programArgs[1]);
  const std::string taskFile(programArgs[2]);
  const std::string referenceFile(programArgs[3]);
  const std::string urdfFile(programArgs[4]);
  const std::string gaitFile(programArgs[5]);
  (void)gaitFile;

  rclcpp::init(argc, argv);
  rclcpp::Node::SharedPtr nodeHandle = std::make_shared<rclcpp::Node>(robotName + "_wb_mpc_full_ik_sliding_sqp");

  WBMpcSlidingContactInterface interface(taskFile, urdfFile, referenceFile, false);

  full_ik_solver::FullIkConfigLoader fullIkConfigLoader(*nodeHandle);
  full_ik_solver::FullIkConfig fullIkConfig = fullIkConfigLoader.load();
  alignFullIkConfigWithMpcInitialState(fullIkConfig, interface.getInitialState(), interface.modelSettings().mpcModelJointNames);

  const FullIkBufferedReferenceConfig bufferedReferenceConfig =
      FullIkBufferedReferenceConfig::load(taskFile, "ik_reference", interface.modelSettings().verboseCppAd);
  const BufferedIkWbMpcReferenceManagerConfig referenceManagerConfig =
      BufferedIkWbMpcReferenceManagerConfig::loadConfig(taskFile, "ik_reference", interface.modelSettings().verboseCppAd);

  std::shared_ptr<FullIkBufferedReference> fullIkReference =
      std::make_shared<FullIkBufferedReference>(bufferedReferenceConfig, fullIkConfig, interface.modelSettings().mpcModelJointNames);
  fullIkReference->start();

  FullIkMpcRosInputBridge inputBridge(*nodeHandle, fullIkConfig, bufferedReferenceConfig, interface.getInitialState(),
                                      interface.modelSettings().mpcModelJointNames, fullIkReference);

  std::shared_ptr<SwingTrajectoryPlanner> swingTrajectoryPlanner =
      std::make_shared<SwingTrajectoryPlanner>(loadSwingTrajectorySettings(taskFile, "swing_trajectory_config", false), N_CONTACTS);
  std::shared_ptr<BufferedIkWbMpcReferenceManager> referenceManager = std::make_shared<BufferedIkWbMpcReferenceManager>(
      GaitSchedule::loadGaitSchedule(referenceFile, interface.modelSettings(), false), std::move(swingTrajectoryPlanner),
      interface.getPinocchioInterface(), interface.getMpcRobotModel(), fullIkReference, referenceManagerConfig);
  referenceManager->setArmSwingReferenceActive(false);

  interface.setSwitchedModelReferenceManager(referenceManager);
  interface.setupOptimalControlProblem();

  SqpMpc mpc(interface.mpcSettings(), interface.sqpSettings(), interface.getOptimalControlProblem(), interface.getInitializer());
  mpc.getSolverPtr()->setReferenceManager(referenceManager);

  auto qos = rclcpp::QoS(1);
  qos.best_effort();

  RCLCPP_INFO(nodeHandle->get_logger(), "Full IK sliding SQP MPC ready: pico_reset=%.1fHz ik=%.1fHz mpc_sample=%.1fHz horizon=%.3f",
              bufferedReferenceConfig.picoInputHz, bufferedReferenceConfig.ikSolverHz, referenceManagerConfig.mpcSampleHz,
              interface.mpcSettings().timeHorizon_);

  MPC_ROS_Interface mpcNode(mpc, robotName);
  mpcNode.launchNodes(nodeHandle, qos);

  fullIkReference->stop();
  return 0;
}
