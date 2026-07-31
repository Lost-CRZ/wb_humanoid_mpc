/******************************************************************************
Copyright (c) 2025, Manuel Yves Galliker. All rights reserved.
Copyright (c) 2024, 1X Technologies. All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

* Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

* Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

* Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
******************************************************************************/

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <ocs2_ros2_interfaces/mpc/MPC_ROS_Interface.h>
#include <ocs2_sqp/SqpMpc.h>

#include <humanoid_common_mpc/common/Types.h>
#include <humanoid_common_mpc/gait/GaitSchedule.h>
#include <humanoid_common_mpc/swing_foot_planner/SwingTrajectoryPlanner.h>
#include <humanoid_wb_mpc/WBMpcInterface.h>
#include <ik_wb_mpc/IkWbMpcReferenceManager.h>
#include <ik_wb_mpc/PlacoWholeBodyIkReference.h>

using namespace ocs2;
using namespace ocs2::humanoid;
using namespace ocs2::humanoid::ik_wb_mpc;

namespace {

std::vector<std::string> armJointNames(const std::string& side) {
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

ArmIkReferenceConfig loadArmConfig(const rclcpp::Node& node,
                                   const std::string& prefix,
                                   const std::string& side,
                                   const std::string& defaultUrdf,
                                   scalar_t rolloutTimeStep) {
  ArmIkReferenceConfig config;
  config.enabled = node.get_parameter(prefix + ".enabled").as_bool();
  config.solver.urdf_path = node.get_parameter(prefix + ".urdf_path").as_string();
  if (config.solver.urdf_path.empty()) {
    config.solver.urdf_path = defaultUrdf;
  }
  config.solver.ee_frame = node.get_parameter(prefix + ".ee_frame").as_string();
  config.solver.elbow_frame = node.get_parameter(prefix + ".elbow_frame").as_string();
  config.solver.use_elbow_task = node.get_parameter(prefix + ".use_elbow").as_bool();
  config.defaultJointPositions = node.get_parameter(prefix + ".default_joint_positions").as_double_array();
  config.solver.joint_names = armJointNames(side);
  config.solver.hz = 1.0 / rolloutTimeStep;
  config.solver.joint_velocity_limit = node.get_parameter(prefix + ".joint_velocity_limit").as_double();
  config.solver.position_weight = node.get_parameter(prefix + ".weights.position").as_double();
  config.solver.orientation_weight = node.get_parameter(prefix + ".weights.orientation").as_double();
  config.solver.elbow_position_weight = node.get_parameter(prefix + ".weights.elbow_position").as_double();
  config.solver.regularization_weight = node.get_parameter(prefix + ".weights.regularization").as_double();
  config.solver.position_deadband = node.get_parameter(prefix + ".deadband.position").as_double();
  config.solver.orientation_deadband = node.get_parameter(prefix + ".deadband.orientation").as_double();
  config.solver.elbow_position_deadband = node.get_parameter(prefix + ".deadband.elbow_position").as_double();
  return config;
}

template <typename T>
T declareAndGet(rclcpp::Node& node, const std::string& name, const T& defaultValue) {
  node.declare_parameter<T>(name, defaultValue);
  return node.get_parameter(name).get_value<T>();
}

PlacoWholeBodyIkReferenceConfig loadIkReferenceConfig(rclcpp::Node& node, const std::string& defaultUrdf) {
  PlacoWholeBodyIkReferenceConfig config;

  config.rolloutTimeStep = declareAndGet<double>(node, "ik_reference.rollout_time_step", 0.002);
  const int64_t outputSamples = declareAndGet<int64_t>(node, "ik_reference.output_samples", 31);
  if (outputSamples < 2) {
    throw std::runtime_error("ik_reference.output_samples must be at least 2");
  }
  config.outputSamples = static_cast<size_t>(outputSamples);

  auto declareArm = [&node](const std::string& prefix, const std::string& side) {
    node.declare_parameter<bool>(prefix + ".enabled", true);
    node.declare_parameter<std::string>(prefix + ".urdf_path", "");
    node.declare_parameter<std::string>(prefix + ".ee_frame", side + "_wrist_yaw_link");
    node.declare_parameter<std::string>(prefix + ".elbow_frame", side + "_elbow_link");
    node.declare_parameter<bool>(prefix + ".use_elbow", false);
    node.declare_parameter<std::vector<double>>(prefix + ".default_joint_positions", std::vector<double>(7, 0.0));
    node.declare_parameter<double>(prefix + ".joint_velocity_limit", 3.0);
    node.declare_parameter<double>(prefix + ".weights.position", 2.0);
    node.declare_parameter<double>(prefix + ".weights.orientation", 0.02);
    node.declare_parameter<double>(prefix + ".weights.elbow_position", 0.25);
    node.declare_parameter<double>(prefix + ".weights.regularization", 0.0001);
    node.declare_parameter<double>(prefix + ".deadband.position", 0.01);
    node.declare_parameter<double>(prefix + ".deadband.orientation", 0.01);
    node.declare_parameter<double>(prefix + ".deadband.elbow_position", 0.015);
  };

  declareArm("ik_reference.left_arm", "left");
  declareArm("ik_reference.right_arm", "right");
  config.leftArm = loadArmConfig(node, "ik_reference.left_arm", "left", defaultUrdf, config.rolloutTimeStep);
  config.rightArm = loadArmConfig(node, "ik_reference.right_arm", "right", defaultUrdf, config.rolloutTimeStep);
  return config;
}

IkWbMpcReferenceManagerConfig loadReferenceManagerConfig(rclcpp::Node& node) {
  IkWbMpcReferenceManagerConfig config;
  config.baseFrame = declareAndGet<std::string>(node, "ik_reference.base_frame", "torso_link");
  config.leftTargetFrame = declareAndGet<std::string>(node, "ik_reference.left_target_frame", "g1_left_hand_target");
  config.rightTargetFrame = declareAndGet<std::string>(node, "ik_reference.right_target_frame", "g1_right_hand_target");
  return config;
}

}  // namespace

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

  auto nodeHandle = std::make_shared<rclcpp::Node>(robotName + "_wb_mpc_ik_sqp");
  auto qos = rclcpp::QoS(1);
  qos.best_effort();

  WBMpcInterface interface(taskFile, urdfFile, referenceFile, false);

  const auto managerConfig = loadReferenceManagerConfig(*nodeHandle);
  const auto ikConfig = loadIkReferenceConfig(*nodeHandle, urdfFile);

  auto tfBuffer = std::make_shared<tf2_ros::Buffer>(nodeHandle->get_clock());
  auto tfListener = std::make_shared<tf2_ros::TransformListener>(*tfBuffer, nodeHandle, false);

  auto swingTrajectoryPlanner = std::make_shared<SwingTrajectoryPlanner>(
      loadSwingTrajectorySettings(taskFile, "swing_trajectory_config", false), N_CONTACTS);
  auto ikReference = std::make_unique<PlacoWholeBodyIkReference>(ikConfig, interface.getMpcRobotModel());
  auto referenceManager = std::make_shared<IkWbMpcReferenceManager>(GaitSchedule::loadGaitSchedule(referenceFile, interface.modelSettings(), false),
                                                                    std::move(swingTrajectoryPlanner), interface.getPinocchioInterface(),
                                                                    interface.getMpcRobotModel(), std::move(ikReference), tfBuffer,
                                                                    nodeHandle->get_clock(), managerConfig);
  referenceManager->setArmSwingReferenceActive(false);

  interface.setSwitchedModelReferenceManager(referenceManager);
  interface.setupOptimalControlProblem();

  SqpMpc mpc(interface.mpcSettings(), interface.sqpSettings(), interface.getOptimalControlProblem(), interface.getInitializer());
  mpc.getSolverPtr()->setReferenceManager(referenceManager);

  RCLCPP_INFO(nodeHandle->get_logger(), "IK SQP MPC ready: rollout_dt=%.4f horizon=%.3f samples=%zu base_frame=%s",
              ikConfig.rolloutTimeStep, interface.mpcSettings().timeHorizon_, ikConfig.outputSamples, managerConfig.baseFrame.c_str());

  MPC_ROS_Interface mpcNode(mpc, robotName);
  mpcNode.launchNodes(nodeHandle, qos);

  return 0;
}
