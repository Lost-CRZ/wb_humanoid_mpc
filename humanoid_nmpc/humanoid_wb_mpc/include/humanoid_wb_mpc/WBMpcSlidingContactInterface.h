#pragma once

#include <memory>
#include <string>

#include <ocs2_core/Types.h>
#include <ocs2_core/penalties/Penalties.h>
#include <ocs2_ddp/DDP_Settings.h>
#include <ocs2_mpc/MPC_Settings.h>
#include <ocs2_oc/rollout/TimeTriggeredRollout.h>
#include <ocs2_pinocchio_interface/PinocchioInterface.h>
#include <ocs2_robotic_tools/common/RobotInterface.h>
#include <ocs2_sqp/SqpSettings.h>

#include "humanoid_common_mpc/common/ModelSettings.h"
#include "humanoid_common_mpc/initialization/WeightCompInitializer.h"
#include "humanoid_common_mpc/reference_manager/SwitchedModelReferenceManager.h"
#include "humanoid_wb_mpc/common/WBAccelMpcRobotModel.h"
#include "humanoid_wb_mpc/common/WBSlidingWheelMpcRobotModel.h"
#include "humanoid_wb_mpc/end_effector/EndEffectorDynamics.h"

namespace ocs2::humanoid {

// WBMpcSlidingContactInterface is the validation OCP for ULH wheel-contact
// rollout.
//
// Input:
// - task.info, reference.info, and the full robot URDF.
// - A SwitchedModelReferenceManager, typically the buffered full-IK manager.
//
// Output:
// - An OCS2 OptimalControlProblem using the existing WB dynamics and costs.
// - Stance foot equalities that keep wheel contact height and flat roll/pitch
//   while releasing x/y/yaw for sliding contact rollout.
//
// Main public API:
// - setSwitchedModelReferenceManager() injects the IK reference manager before
//   OCP setup.
// - setupOptimalControlProblem() builds the validation OCP.
//
// Target/core function:
// - Provide a sibling OCP beside WBMpcInterface without destructively changing
//   the existing locked-foot planner.
class WBMpcSlidingContactInterface : public RobotInterface {
 public:
  enum class InputMode {
    FreeWrench,
    SlidingWheel,
  };

  struct SlidingContactConfig {
    bool enabled = true;
    scalar_t wheelHeightOffset = 0.0;
    scalar_t rollPitchGainScale = 1.0;
    scalar_t zGainScale = 1.0;
    scalar_t planarStabilizerWeight = 0.0;
    scalar_t stabilizerCommandDisableThreshold = 0.02;
    scalar_t planarAccelerationInputCostWeight = 1.0;
  };

  WBMpcSlidingContactInterface(const std::string& taskFile,
                               const std::string& urdfFile,
                               const std::string& referenceFile,
                               bool setupOCP = true,
                               InputMode inputMode = InputMode::FreeWrench);
  ~WBMpcSlidingContactInterface() override = default;

  const OptimalControlProblem& getOptimalControlProblem() const override { return *problemPtr_; }

  const ModelSettings& modelSettings() const { return modelSettings_; }
  const ddp::Settings& ddpSettings() const { return ddpSettings_; }
  const mpc::Settings& mpcSettings() const { return mpcSettings_; }
  const rollout::Settings& rolloutSettings() const { return rolloutSettings_; }
  const sqp::Settings& sqpSettings() { return sqpSettings_; }
  const SlidingContactConfig& slidingContactConfig() const { return slidingContactConfig_; }

  const std::string& getTaskFile() const { return taskFile_; }
  const std::string& getURDFFile() const { return urdfFile_; }
  const std::string& getReferenceFile() const { return referenceFile_; }

  const vector_t& getInitialState() const { return initialState_; }
  const RolloutBase& getRollout() const { return *rolloutPtr_; }
  PinocchioInterface& getPinocchioInterface() { return *pinocchioInterfacePtr_; }
  std::shared_ptr<SwitchedModelReferenceManager> getSwitchedModelReferenceManagerPtr() const { return referenceManagerPtr_; }

  const WeightCompInitializer& getInitializer() const override { return *initializerPtr_; }
  std::shared_ptr<ReferenceManagerInterface> getReferenceManagerPtr() const override { return referenceManagerPtr_; }

  const WBAccelMpcRobotModel<scalar_t>& getMpcRobotModel() const { return *mpcRobotModelPtr_; }
  WBAccelMpcRobotModel<scalar_t>& getMpcRobotModel() { return *mpcRobotModelPtr_; }
  const WBAccelMpcRobotModel<ad_scalar_t>& getMpcRobotModelAD() const { return *mpcRobotModelADPtr_; }
  WBAccelMpcRobotModel<ad_scalar_t>& getMpcRobotModelAD() { return *mpcRobotModelADPtr_; }

  void setSwitchedModelReferenceManager(std::shared_ptr<SwitchedModelReferenceManager> referenceManagerPtr);
  void setupOptimalControlProblem();

 private:
  SlidingContactConfig loadSlidingContactConfig() const;
  std::unique_ptr<StateInputCost> getStateInputQuadraticCost() const;
  std::unique_ptr<StateInputConstraint> getSlidingStanceFootConstraint(const EndEffectorDynamics<scalar_t>& eeDynamics,
                                                                       size_t contactPointIndex) const;
  std::unique_ptr<StateInputConstraint> getLockedStanceFootConstraint(const EndEffectorDynamics<scalar_t>& eeDynamics,
                                                                      size_t contactPointIndex) const;
  std::unique_ptr<StateInputConstraint> getNormalVelocityConstraint(const EndEffectorDynamics<scalar_t>& eeDynamics,
                                                                    size_t contactPointIndex) const;
  std::unique_ptr<StateInputCost> getJointTorqueCost(const std::string& taskFile) const;
  std::unique_ptr<StateInputConstraint> getJointMimicConstraint(size_t mimicIndex) const;

  ModelSettings modelSettings_;
  ddp::Settings ddpSettings_;
  mpc::Settings mpcSettings_;
  sqp::Settings sqpSettings_;

  std::unique_ptr<PinocchioInterface> pinocchioInterfacePtr_;

  std::unique_ptr<OptimalControlProblem> problemPtr_;
  std::shared_ptr<SwitchedModelReferenceManager> referenceManagerPtr_;

  std::unique_ptr<WBAccelMpcRobotModel<scalar_t>> mpcRobotModelPtr_;
  std::unique_ptr<WBAccelMpcRobotModel<ad_scalar_t>> mpcRobotModelADPtr_;

  rollout::Settings rolloutSettings_;
  std::unique_ptr<RolloutBase> rolloutPtr_;
  std::unique_ptr<WeightCompInitializer> initializerPtr_;

  vector_t initialState_;

  const std::string taskFile_;
  const std::string urdfFile_;
  const std::string referenceFile_;
  bool verbose_ = false;
  SlidingContactConfig slidingContactConfig_;
  InputMode inputMode_ = InputMode::FreeWrench;
};

// Sliding-wheel specialization of WBMpcSlidingContactInterface.
//
// Input:
// - Same task/URDF/reference files as the legacy sliding-contact interface.
// - MPC inputs whose first two contact slots are world-frame planar acceleration.
//
// Output:
// - A sliding-wheel OCP and accessors for acceleration slots and reconstructed
//   contact wrenches.
//
// Main public API:
// - getContactPlanarAcceleration() reads the MPC acceleration command.
// - getReconstructedContactWrench() returns [lambda_xy, Fz, M] on the robot.
class WBMpcSlidingWheelInterface final : public WBMpcSlidingContactInterface {
 public:
  WBMpcSlidingWheelInterface(const std::string& taskFile,
                             const std::string& urdfFile,
                             const std::string& referenceFile,
                             bool setupOCP = true);
  ~WBMpcSlidingWheelInterface() override = default;

  vector2_t getContactPlanarAcceleration(const vector_t& input, size_t contactIndex) const;
  vector6_t getReconstructedContactWrench(const vector_t& state, const vector_t& input, size_t contactIndex);

  const WBSlidingWheelMpcRobotModel& getSlidingWheelMpcRobotModel() const;
  WBSlidingWheelMpcRobotModel& getSlidingWheelMpcRobotModel();
  const WBSlidingWheelMpcRobotModelAD& getSlidingWheelMpcRobotModelAD() const;
};

}  // namespace ocs2::humanoid
