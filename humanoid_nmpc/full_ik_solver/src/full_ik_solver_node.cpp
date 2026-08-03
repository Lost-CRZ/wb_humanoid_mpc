#include <chrono>
#include <exception>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "full_ik_solver/common.hpp"
#include "full_ik_solver/config/full_ik_config_loader.hpp"
#include "full_ik_solver/full_ik_solver.hpp"
#include "full_ik_solver/input/pico_button_receiver.hpp"
#include "full_ik_solver/visualization/full_ik_visualizer.hpp"

namespace
{

// ============================================================================
// ROS Message Conversion Helpers
// ============================================================================

Eigen::Affine3d transformMsgToEigen(const geometry_msgs::msg::TransformStamped & msg)
{
  Eigen::Affine3d out = Eigen::Affine3d::Identity();
  out.translation() = Eigen::Vector3d(
    msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z);
  Eigen::Quaterniond q(
    msg.transform.rotation.w, msg.transform.rotation.x,
    msg.transform.rotation.y, msg.transform.rotation.z);
  if (q.norm() < 1e-9) {
    q = Eigen::Quaterniond::Identity();
  }
  out.linear() = q.normalized().toRotationMatrix();
  return out;
}

}  // namespace

// FullIkSolverNode is the ROS transport boundary.
//
// Input:
// - /pico/buttons, /joint_states, and configured TF target frames.
//
// Output:
// - Delegates all publishing to FullIkVisualizer after solver output is ready.
//
// Main public API:
// - Constructor wires parameters, subscriptions, timer, solver, and visualizer.
//
// Target/core function:
// - update() snapshots input, samples TF targets, pushes the solver input, and
//   publishes/self-integrates the latest accepted output.
class FullIkSolverNode final : public rclcpp::Node
{
public:
  FullIkSolverNode()
  : Node("full_ik_solver"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_)
  {
    full_ik_solver::FullIkConfigLoader config_loader(*this);
    config_ = config_loader.load();
    solver_ = std::make_unique<full_ik_solver::FullIkSolver>(config_);
    solver_->start();
    visualizer_ = std::make_unique<full_ik_solver::FullIkVisualizer>(*this, config_);

    for (const full_ik_solver::Side side : full_ik_solver::allSides()) {
      latest_positions_.leg(side) = config_.initialLegPositions(side);
      latest_positions_.arm(side).assign(config_.armParams(side).joint_names.size(), 0.0);
    }

    joy_sub_ = create_subscription<sensor_msgs::msg::Joy>(
      config_.joy_topic, 10,
      [this](const sensor_msgs::msg::Joy::SharedPtr msg) { handleJoy(msg); });
    joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      config_.joint_state_topic, 10,
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) { handleJointState(msg); });

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / config_.publish_rate_hz),
      [this]() { update(); });

    RCLCPP_INFO(
      get_logger(), "full_ik_solver ready: output=%s joy=%s rate=%.1fHz",
      config_.output_joint_state_topic.c_str(), config_.joy_topic.c_str(), config_.publish_rate_hz);
  }

  ~FullIkSolverNode() override
  {
    if (solver_) {
      solver_->stop();
    }
  }

private:
  // --------------------------------------------------------------------------
  // ROS Input Callbacks
  // --------------------------------------------------------------------------

  void handleJoy(const sensor_msgs::msg::Joy::SharedPtr msg)
  {
    const full_ik_solver::PicoPostureButtons buttons = button_receiver_.updateFromJoy(*msg);
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "pico buttons: A=%d B=%d X=%d Y=%d",
      buttons.a ? 1 : 0, buttons.b ? 1 : 0, buttons.x ? 1 : 0, buttons.y ? 1 : 0);
  }

  void handleJointState(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    std::unordered_map<std::string, double> values;
    for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
      values[msg->name[i]] = msg->position[i];
    }

    std::lock_guard<std::mutex> lock(input_mutex_);
    for (const full_ik_solver::Side side : full_ik_solver::allSides()) {
      updateSubset(
        config_.legParams(side).joint_names,
        values,
        latest_positions_.leg(side));
      updateSubset(
        config_.armParams(side).joint_names,
        values,
        latest_positions_.arm(side));
    }
    last_joint_state_time_ = now();
    received_joint_state_ = true;
  }

  // --------------------------------------------------------------------------
  // Timer Tick
  // --------------------------------------------------------------------------

  void update()
  {
    full_ik_solver::FullIkInput input = snapshotInput();
    for (const full_ik_solver::Side side : full_ik_solver::allSides()) {
      input.handTarget(side) = lookupTarget(config_.handTargetFrame(side));
      input.elbowTarget(side) = lookupTarget(config_.elbowTargetFrame(side));
    }
    input.time = now().seconds();

    solver_->setInput(input);
    const std::optional<full_ik_solver::FullIkOutput> output = solver_->latestOutput();
    if (!output.has_value()) {
      return;
    }
    visualizer_->publish(output.value());
    selfIntegrateIfNeeded(output.value());
  }

  // --------------------------------------------------------------------------
  // Solver Input Snapshot
  // --------------------------------------------------------------------------

  full_ik_solver::FullIkInput snapshotInput()
  {
    std::lock_guard<std::mutex> lock(input_mutex_);
    full_ik_solver::FullIkInput input;

    // Pico buttons are command events, not persistent solver state. Consume
    // them once so one stale Joy message cannot keep integrating posture forever.
    input.buttons = button_receiver_.consume();
    input.seed = latest_positions_;
    return input;
  }

  // --------------------------------------------------------------------------
  // TF Targets
  // --------------------------------------------------------------------------

  std::optional<Eigen::Affine3d> lookupTarget(const std::string & frame)
  {
    try {
      const geometry_msgs::msg::TransformStamped tf =
        tf_buffer_.lookupTransform(config_.world_frame, frame, tf2::TimePointZero);
      if (tf.header.stamp.sec != 0 || tf.header.stamp.nanosec != 0) {
        const rclcpp::Time stamp(tf.header.stamp);
        if ((now() - stamp).seconds() > config_.target_timeout_s) {
          return std::nullopt;
        }
      }
      return transformMsgToEigen(tf);
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
  }

  // --------------------------------------------------------------------------
  // Node-Level Self Integration
  // --------------------------------------------------------------------------

  void selfIntegrateIfNeeded(const full_ik_solver::FullIkOutput & output)
  {
    if (!config_.self_integrate_when_no_joint_state) {
      return;
    }
    if (received_joint_state_ && (now() - last_joint_state_time_).seconds() <= config_.joint_state_timeout_s) {
      return;
    }
    std::lock_guard<std::mutex> lock(input_mutex_);
    latest_positions_ = output.positions;
  }

  // --------------------------------------------------------------------------
  // Joint-State Utilities
  // --------------------------------------------------------------------------

  void updateSubset(
    const std::vector<std::string> & names,
    const std::unordered_map<std::string, double> & values,
    std::vector<double> & output)
  {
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

  full_ik_solver::FullIkConfig config_;
  std::unique_ptr<full_ik_solver::FullIkSolver> solver_;
  std::unique_ptr<full_ik_solver::FullIkVisualizer> visualizer_;

  std::mutex input_mutex_;
  full_ik_solver::PicoButtonReceiver button_receiver_;
  full_ik_solver::JointState latest_positions_;
  bool received_joint_state_ = false;
  rclcpp::Time last_joint_state_time_{0, 0, RCL_ROS_TIME};

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<FullIkSolverNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("full_ik_solver"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
