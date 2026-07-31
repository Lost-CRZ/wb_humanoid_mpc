#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <ocs2_core/Types.h>
#include <placo_arm_ik/placo_arm_ik_solver.hpp>

#include <humanoid_common_mpc/common/MpcRobotModelBase.h>

namespace ocs2::humanoid::ik_wb_mpc {

struct ArmIkReferenceConfig {
  bool enabled = true;
  placo_arm_ik::PlacoArmIkSolverParams solver;
  std::vector<double> defaultJointPositions;
};

struct PlacoWholeBodyIkReferenceConfig {
  scalar_t rolloutTimeStep = 0.002;
  size_t outputSamples = 31;
  ArmIkReferenceConfig leftArm;
  ArmIkReferenceConfig rightArm;
};

struct IkTargetPoses {
  std::optional<Eigen::Affine3d> left;
  std::optional<Eigen::Affine3d> right;
};

struct IkRolloutResult {
  scalar_array_t timeTrajectory;
  vector_array_t qTrajectory;
  vector_array_t dqTrajectory;
};

class PlacoWholeBodyIkReference {
 public:
  PlacoWholeBodyIkReference(PlacoWholeBodyIkReferenceConfig config, const MpcRobotModelBase<scalar_t>& mpcRobotModel);

  IkRolloutResult compute(const vector_t& currentMpcState,
                          scalar_t currentTime,
                          scalar_t horizon,
                          const IkTargetPoses& targets);

 private:
  struct ArmState {
    bool enabled = false;
    std::vector<std::string> jointNames;
    std::vector<size_t> mpcIndices;
    std::vector<double> positions;
    std::vector<double> velocities;
    std::unique_ptr<placo_arm_ik::PlacoArmIkSolver> solver;
  };

  void initializeFromMpcState(const vector_t& currentMpcState);
  void setArmFromMpcState(ArmState& arm, const vector_t& mpcJointAngles) const;
  void setSolversFromMpcJointState(const vector_t& mpcJointAngles);
  void advancePersistentState(scalar_t currentTime, const IkTargetPoses& targets);
  void integrateStep(ArmState& arm, const std::optional<Eigen::Affine3d>& target);
  void writeArmsToMpcVectors(vector_t& q, vector_t& dq) const;

  PlacoWholeBodyIkReferenceConfig config_;
  const MpcRobotModelBase<scalar_t>* mpcRobotModelPtr_;

  ArmState leftArm_;
  ArmState rightArm_;

  bool initialized_{false};
  scalar_t lastUpdateTime_{0.0};
  vector_t qIkNow_;
  vector_t dqIkNow_;
};

}  // namespace ocs2::humanoid::ik_wb_mpc
