#pragma once

#include <memory>
#include <string>

#include <humanoid_common_mpc/common/Types.h>
#include <humanoid_common_mpc/reference_manager/SwitchedModelReferenceManager.h>

#include "ik_wb_mpc/FullIkBufferedReference.h"

namespace ocs2::humanoid::ik_wb_mpc {

// BufferedIkWbMpcReferenceManager is the MPC reference boundary for the
// continuously running full IK solver.
//
// Input:
// - FullIkBufferedReference samples produced by the independent IK thread.
// - MPC observation time, horizon, and current state from OCS2.
//
// Output:
// - TargetTrajectories whose joint q/dq are sampled from dense IK output.
// - ModeSchedule forced to all stance for dummy rollout validation.
//
// Main public API:
// - loadConfig() reads reference timing from task.info.
// - modifyReferences() is called by OCS2 before each MPC solve.
//
// Target/core function:
// - Keep timing, all-stance scheduling, and target-state assembly out of ROS
//   callbacks and out of the solver thread itself.
struct BufferedIkWbMpcReferenceManagerConfig {
  scalar_t mpcSampleHz = 60.0;
  bool integrateBaseVelocity = true;
  bool printTrackingMetrics = true;
  scalar_t trackingPrintPeriod = 1.0;
  scalar_t startupMaxBasePositionError = 0.03;
  scalar_t startupMaxJointRmse = 0.05;
  scalar_t zeroCommandReferenceGate = 0.02;

  static BufferedIkWbMpcReferenceManagerConfig loadConfig(const std::string& infoFile,
                                                          const std::string& prefix,
                                                          bool verbose);
  void validate() const;
};

class BufferedIkWbMpcReferenceManager final : public SwitchedModelReferenceManager {
 public:
  BufferedIkWbMpcReferenceManager(std::shared_ptr<GaitSchedule> gaitSchedulePtr,
                                  std::shared_ptr<SwingTrajectoryPlanner> swingTrajectoryPtr,
                                  const PinocchioInterface& pinocchioInterface,
                                  const MpcRobotModelBase<scalar_t>& mpcRobotModel,
                                  std::shared_ptr<FullIkBufferedReference> fullIkReferencePtr,
                                  BufferedIkWbMpcReferenceManagerConfig config);

 protected:
  void modifyReferences(scalar_t initTime,
                        scalar_t finalTime,
                        const vector_t& initState,
                        size_t initMode,
                        TargetTrajectories& targetTrajectories,
                        ModeSchedule& modeSchedule) override;

 private:
  struct ReferenceTrackingMetric {
    scalar_t basePositionError = 0.0;
    scalar_t baseHeightError = 0.0;
    scalar_t currentBaseHeight = 0.0;
    scalar_t targetBaseHeight = 0.0;
    scalar_t yawError = 0.0;
    scalar_t targetVelocityX = 0.0;
    scalar_t targetVelocityY = 0.0;
    scalar_t targetYawRate = 0.0;
    scalar_t jointRmse = 0.0;
    scalar_t velocityCommandNorm = 0.0;
    scalar_t validSampleRatio = 0.0;
    std::string ikStatus;
    size_t sampleCount = 0;
  };

  ModeSchedule makeAllStanceSchedule(scalar_t initTime, scalar_t finalTime) const;
  TargetTrajectories makeTargetTrajectories(scalar_t initTime,
                                            scalar_t horizon,
                                            const vector_t& initState,
                                            const FullIkReferenceTrajectory& ikTrajectory) const;
  ReferenceTrackingMetric computeTrackingMetric(const vector_t& initState,
                                                const TargetTrajectories& targetTrajectories,
                                                const FullIkReferenceTrajectory& ikTrajectory) const;
  void printTrackingMetric(scalar_t initTime, const ReferenceTrackingMetric& metric) const;
  vector6_t integrateBasePose(const vector6_t& initialPose,
                              const scalar_array_t& times,
                              const std::vector<vector4_t>& velocityCommands,
                              size_t sampleIndex) const;
  bool acceptStartupSample(const vector6_t& initialBasePose,
                           const vector_t& initialQ,
                           const vector6_t& sampleBasePose,
                           const vector_t& sampleQ,
                           const vector4_t& command) const;
  vector_t makeTargetState(const vector6_t& basePose,
                           const vector6_t& baseVelocity,
                           const vector_t& q,
                           const vector_t& dq) const;

  std::shared_ptr<FullIkBufferedReference> fullIkReferencePtr_;
  BufferedIkWbMpcReferenceManagerConfig config_;
  mutable scalar_t lastTrackingPrintTime_ = -1.0e9;
  mutable bool startupReferenceAccepted_ = false;
};

}  // namespace ocs2::humanoid::ik_wb_mpc
