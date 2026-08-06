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

#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematics.h>
#include <ocs2_ros2_interfaces/mrt/MRT_ROS_Dummy_Loop.h>
#include <ocs2_ros2_interfaces/mrt/MRT_ROS_Interface.h>

#include "humanoid_common_mpc_ros2/visualization/HumanoidVisualizer.h"

#include <humanoid_wb_mpc/WBMpcSlidingContactInterface.h>
#include "humanoid_wb_mpc/common/WBAccelPinocchioStateInputMapping.h"

using namespace ocs2;
using namespace ocs2::humanoid;

namespace {

enum class MpcInputMode {
  FreeWrench,
  SlidingWheel,
};

MpcInputMode parseMpcInputMode(const std::string& value) {
  if (value == "free_wrench" || value == "legacy") {
    return MpcInputMode::FreeWrench;
  }
  if (value == "sliding_wheel") {
    return MpcInputMode::SlidingWheel;
  }
  throw std::runtime_error("Unsupported mpc_input_mode '" + value + "'. Expected 'sliding_wheel' or 'free_wrench'.");
}

const char* toString(MpcInputMode mode) {
  switch (mode) {
    case MpcInputMode::FreeWrench:
      return "free_wrench";
    case MpcInputMode::SlidingWheel:
      return "sliding_wheel";
  }
  return "unknown";
}

std::unique_ptr<WBMpcSlidingContactInterface> makeDummyInterface(const std::string& taskFile,
                                                                 const std::string& urdfFile,
                                                                 const std::string& referenceFile,
                                                                 MpcInputMode mode) {
  switch (mode) {
    case MpcInputMode::FreeWrench:
      return std::make_unique<WBMpcSlidingContactInterface>(taskFile, urdfFile, referenceFile, true,
                                                            WBMpcSlidingContactInterface::InputMode::FreeWrench);
    case MpcInputMode::SlidingWheel:
      return std::make_unique<WBMpcSlidingWheelInterface>(taskFile, urdfFile, referenceFile);
  }
  throw std::logic_error("Unhandled MPC input mode");
}

}  // namespace

int main(int argc, char** argv) {
  std::vector<std::string> programArgs;
  programArgs = rclcpp::remove_ros_arguments(argc, argv);
  if (programArgs.size() < 5) {
    throw std::runtime_error("No robot name, config folder, target command file, or description name specified. Aborting.");
  }

  const std::string robotName(programArgs[1]);
  const std::string taskFile(programArgs[2]);
  const std::string referenceFile(programArgs[3]);
  const std::string urdfFile(programArgs[4]);

  // Initialize ros2 node
  rclcpp::init(argc, argv);
  // auto nodeHandle = std::make_shared<rclcpp::Node>(robotName + "_dummy_mrt");
  auto qos = rclcpp::QoS(1);
  qos.best_effort();

  // Robot interface
  rclcpp::Node::SharedPtr nodeHandle = std::make_shared<rclcpp::Node>(robotName + "_mrt");
  const MpcInputMode mpcInputMode = parseMpcInputMode(nodeHandle->declare_parameter<std::string>("mpc_input_mode", "sliding_wheel"));
  const bool useRolloutDynamics = nodeHandle->declare_parameter<bool>("dummy.use_rollout_dynamics", false);
  RCLCPP_INFO(nodeHandle->get_logger(), "Dummy MPC input mode: %s", toString(mpcInputMode));
  RCLCPP_INFO(nodeHandle->get_logger(), "Dummy rollout dynamics: %s", useRolloutDynamics ? "enabled" : "disabled");

  std::unique_ptr<WBMpcSlidingContactInterface> interfacePtr = makeDummyInterface(taskFile, urdfFile, referenceFile, mpcInputMode);
  WBMpcSlidingContactInterface& interface = *interfacePtr;

  // MRT
  MRT_ROS_Interface mrt(robotName);
  if (useRolloutDynamics) {
    mrt.initRollout(&interface.getRollout());
  }
  mrt.launchNodes(nodeHandle, qos);

  std::shared_ptr<HumanoidVisualizer> humanoidVisualizer(
      new HumanoidVisualizer(taskFile, interface.getPinocchioInterface(), interface.getMpcRobotModel(), nodeHandle));

  // Realtime mode keeps dummy TF/joint-state observers publishing from the latest policy.
  MRT_ROS_Dummy_Loop dummySimulator(mrt, 80, -1.0);
  dummySimulator.subscribeObservers({humanoidVisualizer});

  // Initial state
  SystemObservation initObservation;
  initObservation.state = interface.getInitialState();
  std::cout << "initial state:" << initObservation.state << std::endl;
  initObservation.input = vector_t::Zero(interface.getMpcRobotModel().getInputDim());
  initObservation.mode = ModeNumber::STANCE;

  // Initial command
  TargetTrajectories initTargetTrajectories({0.0}, {initObservation.state}, {initObservation.input});

  // run dummy
  dummySimulator.run(initObservation, initTargetTrajectories);

  // Successful exit
  return 0;
}
