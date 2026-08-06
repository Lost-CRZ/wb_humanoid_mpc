#pragma once

#include <atomic>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <proxsuite/proxqp/dense/dense.hpp>

#include "common.h"
#include "interface/robotBackEndInterface.h"
#include "ulh_robot_backend/PDControllerTpl.hpp"

namespace ulh_robot_backend
{

class TwoWDTwoWSControllerCore
{
public:
  explicit TwoWDTwoWSControllerCore(const TwoWDTwoWSControllerConfig & config);

  void reset();

  TwoWDTwoWSControllerOutput compute(const TwoWDTwoWSControllerInput & input);

private:
  static double unwrapNear(double angle, double reference);
  static double approach(double current, double target, double maximum_delta);
  static double signedDirection(double value);
  static double wheelSpeedSquared(const PlanarVelocity & command, double wheel_x);
  static double wheelAccelerationAlongHeading(
    const PlanarAcceleration & command,
    double wheel_x,
    double steering);
  static double wheelForceAlongHeading(
    const PlanarForce & command,
    double steering);
  static double weightedVelocityError(
    const PlanarVelocity & velocity,
    const PlanarVelocity & reference,
    const QPSolverConfig & config);
  static std::pair<double, double> velocityLimitedTorqueBounds(
    double torque_limit,
    double velocity_constant,
    double velocity_per_torque,
    double velocity_limit);
  static TwoWDTwoWSWheelTarget solveWheel(
    double velocity_x,
    double velocity_y,
    double steering_reference,
    double previous_drive_direction,
    double minimum_speed,
    double reverse_hysteresis);

  PlanarVelocity limitLocalVelocity(const PlanarVelocity & command) const;
  PlanarVelocity uniformLimitLocalVelocity(const PlanarVelocity & command) const;
  PlanarVelocity projectLocalVelocityWeighted(const PlanarVelocity & command) const;
  bool isLocalVelocityFeasible(const PlanarVelocity & command, double tolerance) const;
  bool projectVelocityWithMultipliers(
    const PlanarVelocity & command,
    double front_multiplier,
    double rear_multiplier,
    PlanarVelocity & result) const;
  bool solveSingleActiveProjection(
    const PlanarVelocity & command,
    bool front_active,
    PlanarVelocity & result) const;
  bool solveBothActiveProjection(const PlanarVelocity & command, PlanarVelocity & result) const;
  std::array<double, 2> steeringAlignmentGate(
    const std::array<TwoWDTwoWSModuleState, 2> & state,
    bool have_state,
    const std::array<TwoWDTwoWSWheelTarget, 2> & target) const;
  std::array<double, 2> solveTorqueQP(
    const std::array<double, 4> & h,
    const std::array<double, 2> & g,
    const std::array<double, 2> & lower,
    const std::array<double, 2> & upper);
  TwoWDTwoWSModuleTorque solveModuleQP(
    const TwoWDTwoWSModuleState & state,
    double desired_steering,
    double desired_drive_velocity,
    double desired_drive_force,
    double normal_force,
    double dt);

  QPSolverConfig qp_config_;
  PDController steering_pd_;
  PDController drive_pd_;
  proxsuite::proxqp::dense::QP<double> module_qp_;
  bool module_qp_initialized_{false};
  std::array<double, 2> previous_steering_{0.0, 0.0};
  std::array<double, 2> previous_drive_direction_{1.0, 1.0};
  std::array<double, 2> tracked_drive_velocity_{0.0, 0.0};
};

struct TwoWDTwoWSJointNames
{
  std::string local_frame;
  std::array<std::string, 2> steering;
  std::array<std::string, 2> drive;
};

class TwoWDTwoWSController
{
public:
  TwoWDTwoWSController(
    const std::string & controller_config_path,
    const std::string & model_info_path,
    RobotBackEndInterface & robot_backend,
    TwoWDTwoWSJointNames joint_names,
    double running_hz);
  ~TwoWDTwoWSController();

  TwoWDTwoWSController(const TwoWDTwoWSController &) = delete;
  TwoWDTwoWSController & operator=(const TwoWDTwoWSController &) = delete;

  void start();
  void stop();
  bool isRunning() const noexcept;
  void rethrowWorkerException() const;

  void setLocalVelocityCommand(const PlanarVelocity & command);
  bool getLastOutput(TwoWDTwoWSControllerOutput & output) const;
  const std::string & localFrame() const noexcept;

private:
  struct RuntimeConfig
  {
    TwoWDTwoWSControllerConfig controller;
    double normal_force_per_wheel{0.0};
    double command_timeout{0.5};
  };

  TwoWDTwoWSController(
    RuntimeConfig runtime_config,
    RobotBackEndInterface & robot_backend,
    TwoWDTwoWSJointNames joint_names,
    double running_hz);

  static RuntimeConfig loadConfig(
    const std::string & controller_config_path,
    const std::string & model_info_path);

  void controllerLoop();
  void fillModuleState(
    const JointStates & joint_states,
    std::array<TwoWDTwoWSModuleState, 2> & module_state) const;
  void publishTorques(const TwoWDTwoWSControllerOutput & output);
  void publishZeroTorques() noexcept;

  TwoWDTwoWSControllerCore core_;
  RobotBackEndInterface & robot_backend_;
  TwoWDTwoWSJointNames joint_names_;
  std::array<std::size_t, 2> steering_indices_{};
  std::array<std::size_t, 2> drive_indices_{};
  std::vector<std::string> commanded_joint_names_;

  std::chrono::nanoseconds period_{};
  double nominal_dt_{0.002};
  double normal_force_per_wheel_{0.0};
  double command_timeout_{0.0};

  mutable std::mutex command_mutex_;
  PlanarVelocity local_velocity_command_;
  std::uint64_t command_sequence_{0};

  mutable std::mutex output_mutex_;
  TwoWDTwoWSControllerOutput last_output_;
  bool have_output_{false};

  std::atomic<bool> stop_requested_{false};
  std::atomic<bool> running_{false};
  std::thread worker_;

  mutable std::mutex worker_exception_mutex_;
  std::exception_ptr worker_exception_;
};

}  // namespace ulh_robot_backend
