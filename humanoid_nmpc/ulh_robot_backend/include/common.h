#pragma once

#include <array>
#include <limits>
#include <string>
#include <vector>

namespace ulh_robot_backend
{

struct PDJointConfig
{
  std::string joint_name;
  double kp{};
  double kd{};
  double default_angle{};
  double effort_limit{std::numeric_limits<double>::infinity()};
};

struct QPSolverConfig
{
  double wheel_radius{0.0524974};
  double front_wheel_x{0.18492};
  double rear_wheel_x{-0.18508};
  double minimum_steering_speed{0.001};

  double max_drive_velocity{3.769911184308};
  double max_drive_acceleration{30.0};
  double max_drive_torque{9.0};
  double max_steering_velocity{11.519173063163};
  double max_steering_torque{9.0};

  double qp_dt{0.002};
  double steering_inertia_z{0.00040726};
  double drive_inertia_z{0.000613};
  double drive_inertia_y{0.000865};

  double friction_mu{1.2};
  double contact_patch_radius{0.025};
  double friction_velocity_deadband{0.001};

  double qp_steering_angle_weight{100.0};
  double qp_drive_velocity_weight{1.0};
  double qp_drive_force_weight{0.0};
  double qp_steering_torque_weight{0.01};
  double qp_drive_torque_weight{0.01};
  double steering_reverse_hysteresis_rad{0.10};

  bool enable_planar_velocity_projection{true};
  double planar_vx_weight{0.2};
  double planar_vy_weight{1.0};
  double planar_wz_weight{0.5};
  double planar_projection_tolerance{1.0e-6};
};

struct TwoWDTwoWSPDConfig
{
  PDJointConfig drive;
  PDJointConfig steering;
};

struct TwoWDTwoWSControllerConfig
{
  TwoWDTwoWSPDConfig pd;
  QPSolverConfig qp;
};

struct PlanarVelocity
{
  // Planar twist in the owning 2WD-2WS unit's local attach-link frame.
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct PlanarAcceleration
{
  // Planar acceleration in the owning 2WD-2WS unit's local attach-link frame.
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct PlanarForce
{
  // Planar force applied by the lower unit on the upper G1 in local attach-link frame.
  double x{0.0};
  double y{0.0};
};

struct TwoWDTwoWSModuleState
{
  double steering_position{0.0};
  double steering_velocity{0.0};
  double drive_velocity{0.0};
};

struct TwoWDTwoWSWheelTarget
{
  double steering{0.0};
  double linear_speed{0.0};
};

struct TwoWDTwoWSModuleTorque
{
  double steering_feedforward{0.0};
  double steering_feedback{0.0};
  double steering_command{0.0};
  double drive_feedforward{0.0};
  double drive_feedback{0.0};
  double drive_command{0.0};
};

struct TwoWDTwoWSControllerInput
{
  PlanarVelocity desired_local_velocity;
  PlanarAcceleration desired_local_acceleration;
  PlanarForce desired_local_planar_force;
  std::array<TwoWDTwoWSModuleState, 2> module_state{};
  bool have_module_state{false};
  double normal_force_per_wheel{0.0};
  double dt{0.002};
};

struct TwoWDTwoWSControllerOutput
{
  PlanarVelocity limited_local_velocity;
  std::array<TwoWDTwoWSWheelTarget, 2> wheel_target{};
  std::array<double, 2> drive_velocity_target{0.0, 0.0};
  std::array<TwoWDTwoWSModuleTorque, 2> module_torque{};
};

struct JointStates
{
  double observation_timestamp{0.0};
  std::vector<std::string> joint_names;
  std::vector<double> joint_position;
  std::vector<double> joint_velocity;
  // Estimated actuator torque after backend-side control and saturation.
  std::vector<double> joint_torque_estimate;
};

struct BaseState
{
  double observation_timestamp{0.0};
  std::array<double, 3> position{};
  std::array<double, 4> orientation{1.0, 0.0, 0.0, 0.0};
  std::array<double, 3> linear_velocity{};
  std::array<double, 3> angular_velocity{};
};

struct JointCmd
{
  std::vector<std::string> joint_names;
  std::vector<double> joint_position;
  std::vector<double> joint_velocity;
  std::vector<double> joint_torque;
};

}  // namespace ulh_robot_backend
