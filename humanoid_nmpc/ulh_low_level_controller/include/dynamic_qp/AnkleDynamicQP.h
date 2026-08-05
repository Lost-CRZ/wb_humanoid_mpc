#pragma once

#include <Eigen/Core>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <proxsuite/proxqp/dense/dense.hpp>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <exception>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "interface/robotBackEndInterface.h"

namespace ulh_low_level_controller
{

class AnkleDynamicsQP
{
public:
  struct Result
  {
    double observation_timestamp{0.0};
    double left_lateral_force{0.0};
    double left_vertical_force{0.0};
    double left_roll_moment{0.0};
    double right_lateral_force{0.0};
    double right_vertical_force{0.0};
    double right_roll_moment{0.0};
    double left_hip_roll_feedforward{0.0};
    double right_hip_roll_feedforward{0.0};
    double left_ankle_roll_feedforward{0.0};
    double right_ankle_roll_feedforward{0.0};
    double left_module_roll{0.0};
    double right_module_roll{0.0};
    double max_constraint_violation{0.0};
    bool success{false};
    std::string status;
  };

  AnkleDynamicsQP(
    const std::string & controller_config_path,
    const std::string & model_info_path,
    const std::string & combined_robot_urdf,
    RobotBackEndInterface & robot_backend,
    double running_hz = 500.0);
  ~AnkleDynamicsQP();

  AnkleDynamicsQP(const AnkleDynamicsQP &) = delete;
  AnkleDynamicsQP & operator=(const AnkleDynamicsQP &) = delete;
  AnkleDynamicsQP(AnkleDynamicsQP &&) = delete;
  AnkleDynamicsQP & operator=(AnkleDynamicsQP &&) = delete;

  void start();
  void stop();
  bool isRunning() const noexcept;
  void rethrowWorkerException() const;
  bool getLastResult(Result & result) const;

private:
  struct Config
  {
    double nominal_dt{0.002};
    double gravity{9.81};
    double g1_mass{0.0};
    Eigen::Vector3d g1_com_base{Eigen::Vector3d::Zero()};
    double wheel_radius{0.0524974};

    double module_roll_kp{120.0};
    double module_roll_kd{12.0};
    double module_roll_weight{100.0};
    double g1_lateral_weight{100.0};
    double g1_vertical_weight{100.0};
    double g1_roll_weight{100.0};
    double symmetric_load_weight{1.0};
    double force_regularization_weight{1.0e-6};
    double moment_regularization_weight{1.0e-6};
    double wrench_rate_weight{1.0e-3};

    double friction_mu{1.2};
    double min_normal_force{0.0};
    double max_normal_force{1000.0};
    double max_roll_moment{35.0};
    double left_ankle_moment_sign{1.0};
    double right_ankle_moment_sign{1.0};
    double hip_feedforward_coefficient{1.0};
    double ankle_feedforward_coefficient{1.0};
    double failure_ramp_rate{200.0};
    double failure_timeout{0.1};
  };

  struct RuntimeConfig
  {
    Config controller;
  };

  struct JointMapping
  {
    std::size_t backend_index{0};
    pinocchio::JointIndex pinocchio_joint{0};
    int q_index{0};
    int v_index{0};
    int nq{0};
    int nv{0};
  };

  struct ModelState
  {
    Eigen::VectorXd q;
    Eigen::VectorXd v;
    Eigen::VectorXd a;
  };

  struct QPWorkspace
  {
    Eigen::Matrix<double, 6, 6> h{Eigen::Matrix<double, 6, 6>::Zero()};
    Eigen::Matrix<double, 6, 1> g{Eigen::Matrix<double, 6, 1>::Zero()};
    Eigen::Matrix<double, 8, 6> inequality_matrix{
      Eigen::Matrix<double, 8, 6>::Zero()};
    Eigen::Matrix<double, 8, 1> inequality_lower{
      Eigen::Matrix<double, 8, 1>::Zero()};
    Eigen::Matrix<double, 8, 1> inequality_upper{
      Eigen::Matrix<double, 8, 1>::Zero()};
  };

  AnkleDynamicsQP(
    RuntimeConfig runtime_config,
    const std::string & combined_robot_urdf,
    RobotBackEndInterface & robot_backend,
    double running_hz);

  static RuntimeConfig loadConfig(
    const std::string & controller_config_path,
    const std::string & model_info_path);
  static pinocchio::Model buildCombinedModel(const std::string & robot_urdf);

  void initializeModelMappings();
  void updateModelState(
    const JointStates & joint_states,
    const BaseState & base_state);
  QPWorkspace buildQPWorkspace(double dt) const;
  Result solveCycle(
    const JointStates & joint_states,
    const BaseState & base_state,
    double dt);
  void realizeHipRollTorques(
    const Eigen::Matrix<double, 6, 1> & solution,
    Result & result);
  void publishResult(const Result & result);
  void publishFailure(double timestamp, double dt, const std::string & reason);
  void publishZeroTorques() noexcept;
  void controllerLoop();

  static void addLeastSquaresCost(
    const Eigen::Matrix<double, Eigen::Dynamic, 6> & a,
    const Eigen::VectorXd & b,
    double weight,
    QPWorkspace & workspace);
  static double frameRoll(const pinocchio::SE3 & placement);

  static constexpr int kLeftFy = 0;
  static constexpr int kLeftFz = 1;
  static constexpr int kLeftMx = 2;
  static constexpr int kRightFy = 3;
  static constexpr int kRightFz = 4;
  static constexpr int kRightMx = 5;

  Config config_;
  RobotBackEndInterface & robot_backend_;
  pinocchio::Model model_;
  pinocchio::Data data_;
  ModelState model_state_;
  std::vector<JointMapping> joint_mappings_;

  pinocchio::FrameIndex left_load_frame_{0};
  pinocchio::FrameIndex right_load_frame_{0};
  pinocchio::FrameIndex left_front_wheel_frame_{0};
  pinocchio::FrameIndex left_rear_wheel_frame_{0};
  pinocchio::FrameIndex right_front_wheel_frame_{0};
  pinocchio::FrameIndex right_rear_wheel_frame_{0};
  pinocchio::JointIndex left_hip_roll_joint_{0};
  pinocchio::JointIndex right_hip_roll_joint_{0};
  pinocchio::JointIndex left_ankle_roll_joint_{0};
  pinocchio::JointIndex right_ankle_roll_joint_{0};

  std::unique_ptr<proxsuite::proxqp::dense::QP<double>> qp_;
  bool qp_initialized_{false};
  Eigen::Matrix<double, 6, 1> previous_wrench_{
    Eigen::Matrix<double, 6, 1>::Zero()};
  bool have_previous_wrench_{false};
  double consecutive_failure_duration_{0.0};

  const std::vector<std::string> commanded_joint_names_{
    "left_hip_roll_joint",
    "right_hip_roll_joint",
    "left_ankle_roll_joint",
    "right_ankle_roll_joint"};
  std::vector<double> last_published_torques_{0.0, 0.0, 0.0, 0.0};

  std::chrono::nanoseconds period_{};
  std::atomic<bool> stop_requested_{false};
  std::atomic<bool> running_{false};
  std::thread worker_;

  mutable std::mutex result_mutex_;
  Result last_result_;
  bool have_result_{false};

  mutable std::mutex worker_exception_mutex_;
  std::exception_ptr worker_exception_;
};

}  // namespace ulh_low_level_controller
