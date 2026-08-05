#pragma once

#include <mujoco/mujoco.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <exception>
#include <limits>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "interface/robotBackEndInterface.h"

namespace ulh_low_level_controller
{

class MujocoSimulatorThread final : public RobotBackEndInterface
{
public:
  MujocoSimulatorThread(
    const std::string & model_config_path,
    const std::string & pd_config_path,
    const std::string & monitor_config_path,
    rclcpp::Node::SharedPtr monitor_node,
    double physics_rate_hz,
    double pd_control_rate_hz = 500.0,
    double runtime_rate_scale = 1.0,
    bool initialize_qpos_from_pd_defaults = true);
  ~MujocoSimulatorThread() override;

  void start() override;
  void stop() override;
  bool isRunning() const noexcept override;

  void rethrowWorkerException() const override;

private:
  struct JointHandle
  {
    std::string name;
    int joint_id{-1};
    int qpos_address{-1};
    int dof_address{-1};
  };

  struct JointPdParams
  {
    double kp{0.0};
    double kd{0.0};
    double default_position{0.0};
    double effort_limit{std::numeric_limits<double>::infinity()};
  };

  void loadModel(const std::string & model_config_path);
  void discoverJoints();
  void discoverFloatingBase();
  void loadPdConfig(const std::string & pd_config_path);
  void initializeQposFromPdDefaults();
  void initializeBuffers();

  void simulationLoop();
  void simulationStep(
    JointCmd & command,
    JointStates & joint_states,
    BaseState & base_state,
    bool update_command);
  void updateControlTorque(const JointCmd & command);
  void fillJointStates(JointStates & joint_states) const;
  void fillBaseState(BaseState & base_state) const;

  static std::array<double, 3> rotateWorldToLocal(
    const mjtNum * rotation_local_to_world,
    const mjtNum * vector_world);

  mjModel * model_{nullptr};
  mjData * data_{nullptr};

  std::vector<JointHandle> joints_;
  std::unordered_map<std::string, std::size_t> joint_index_by_name_;
  std::vector<JointPdParams> pd_params_;
  std::vector<double> held_control_torque_;

  int floating_joint_id_{-1};
  int base_body_id_{-1};

  double physics_rate_hz_{0.0};
  double pd_control_rate_hz_{0.0};
  double runtime_rate_scale_{1.0};
  bool initialize_qpos_from_pd_defaults_{true};
  double command_update_period_s_{0.0};
  std::chrono::nanoseconds physics_period_{};

  std::atomic<bool> stop_requested_{false};
  std::atomic<bool> running_{false};
  std::thread worker_;

  mutable std::mutex worker_exception_mutex_;
  std::exception_ptr worker_exception_;
};

}  // namespace ulh_low_level_controller
