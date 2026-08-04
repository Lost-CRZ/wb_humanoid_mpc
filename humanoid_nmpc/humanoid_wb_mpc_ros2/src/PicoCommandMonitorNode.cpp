#include <cmath>
#include <cstdint>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>

#include <full_ik_solver/common.hpp>
#include <full_ik_solver/input/pico_button_receiver.hpp>
#include <humanoid_common_mpc/common/Types.h>

using namespace ocs2;

namespace {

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

}  // namespace

// PicoCommandMonitor prints Pico command events in a standalone terminal.
//
// Input:
// - sensor_msgs::msg::Joy from the configured Pico Joy topic.
//
// Output:
// - Semantic posture command logs and throttled Joy transport health.
//
// Main public API:
// - Constructor wires parameters, subscription, and health timer.
//
// Target/core function:
// - handleJoy() uses the same PicoButtonReceiver event latch as the MPC node,
//   so the debug terminal reflects the actual command parsing logic.
class PicoCommandMonitor final : public rclcpp::Node {
 public:
  PicoCommandMonitor()
      : rclcpp::Node("pico_command_monitor") {
    loadParameters();

    joySub_ = create_subscription<sensor_msgs::msg::Joy>(
        joyTopic_, 10, [this](const sensor_msgs::msg::Joy::SharedPtr msg) { handleJoy(msg); });
    healthTimer_ = create_wall_timer(std::chrono::duration<double>(healthPeriod_), [this]() { printHealth(); });

    RCLCPP_INFO(get_logger(), "pico command monitor ready: joy_topic=%s", joyTopic_.c_str());
  }

 private:
  struct VelocityAxisConfig {
    int vx = 0;
    int vy = 1;
    int height = 2;
    int yaw = 3;
    vector4_t scale = vector4_t::Zero();
    double deadband = 0.08;
  };

  // --------------------------------------------------------------------------
  // Setup
  // --------------------------------------------------------------------------

  void loadParameters() {
    joyTopic_ = declareAndGet<std::string>(*this, "joy_topic", "/pico/buttons");
    healthPeriod_ = declareAndGet<double>(*this, "print_health_period", 1.0);

    axisConfig_.vx = declaredAxis(*this, "pico_velocity.axis.vx", axisConfig_.vx);
    axisConfig_.vy = declaredAxis(*this, "pico_velocity.axis.vy", axisConfig_.vy);
    axisConfig_.height = declaredAxis(*this, "pico_velocity.axis.height", axisConfig_.height);
    axisConfig_.yaw = declaredAxis(*this, "pico_velocity.axis.yaw", axisConfig_.yaw);
    axisConfig_.scale(0) = declareAndGet<double>(*this, "pico_velocity.scale.vx", 0.35);
    axisConfig_.scale(1) = declareAndGet<double>(*this, "pico_velocity.scale.vy", 0.35);
    axisConfig_.scale(2) = declareAndGet<double>(*this, "pico_velocity.scale.height", 0.0);
    axisConfig_.scale(3) = declareAndGet<double>(*this, "pico_velocity.scale.yaw", 0.8);
    axisConfig_.deadband = declareAndGet<double>(*this, "pico_velocity.deadband", axisConfig_.deadband);

    if (healthPeriod_ <= 0.0) {
      throw std::runtime_error("print_health_period must be positive");
    }
  }

  // --------------------------------------------------------------------------
  // Command And Health Reporting
  // --------------------------------------------------------------------------

  void handleJoy(const sensor_msgs::msg::Joy::SharedPtr msg) {
    buttonReceiver_.updateFromJoy(*msg);
    latestJoy_ = *msg;
    lastJoyTime_ = now();
    receivedJoy_ = true;
    ++joyCount_;

    const full_ik_solver::PicoPostureButtons commands = buttonReceiver_.consume();
    if (full_ik_solver::hasPostureCommand(commands)) {
      const vector4_t baseCommand = baseVelocityCommand(*msg);
      RCLCPP_INFO(get_logger(), "pico posture cmd: %s; base_cmd vx=%.3f vy=%.3f height=%.3f wz=%.3f",
                  full_ik_solver::postureCommandText(commands).c_str(), baseCommand(0), baseCommand(1), baseCommand(2), baseCommand(3));
    }
  }

  void printHealth() const {
    if (!receivedJoy_) {
      RCLCPP_WARN(get_logger(), "pico pipeline: no Joy received on %s", joyTopic_.c_str());
      return;
    }

    const vector4_t baseCommand = baseVelocityCommand(latestJoy_);
    const double joyAge = (now() - lastJoyTime_).seconds();
    RCLCPP_INFO(get_logger(),
                "pico pipeline: joy_age=%.3fs count=%zu axes=%zu buttons=%zu raw_axes=(%.3f, %.3f, %.3f, %.3f) "
                "base_cmd=(%.3f, %.3f, %.3f)",
                joyAge, joyCount_, latestJoy_.axes.size(), latestJoy_.buttons.size(), axisValue(latestJoy_, 0), axisValue(latestJoy_, 1),
                axisValue(latestJoy_, 2), axisValue(latestJoy_, 3), baseCommand(0), baseCommand(1), baseCommand(3));
  }

  vector4_t baseVelocityCommand(const sensor_msgs::msg::Joy& joy) const {
    vector4_t command = vector4_t::Zero();
    command(0) = axisConfig_.scale(0) * deadbandAxis(axisValue(joy, axisConfig_.vx), axisConfig_.deadband);
    command(1) = axisConfig_.scale(1) * deadbandAxis(axisValue(joy, axisConfig_.vy), axisConfig_.deadband);
    command(2) = axisConfig_.scale(2) * deadbandAxis(axisValue(joy, axisConfig_.height), axisConfig_.deadband);
    command(3) = axisConfig_.scale(3) * deadbandAxis(axisValue(joy, axisConfig_.yaw), axisConfig_.deadband);
    return command;
  }

  std::string joyTopic_;
  double healthPeriod_ = 1.0;
  VelocityAxisConfig axisConfig_;
  full_ik_solver::PicoButtonReceiver buttonReceiver_;

  sensor_msgs::msg::Joy latestJoy_;
  rclcpp::Time lastJoyTime_;
  size_t joyCount_ = 0;
  bool receivedJoy_ = false;

  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joySub_;
  rclcpp::TimerBase::SharedPtr healthTimer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PicoCommandMonitor>());
  rclcpp::shutdown();
  return 0;
}
