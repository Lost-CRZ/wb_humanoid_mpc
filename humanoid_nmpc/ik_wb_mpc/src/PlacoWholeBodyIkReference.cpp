#include "ik_wb_mpc/PlacoWholeBodyIkReference.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace ocs2::humanoid::ik_wb_mpc {
namespace {

std::vector<double> defaultPositionsFor(const ArmIkReferenceConfig& config) {
  if (!config.defaultJointPositions.empty()) {
    if (config.defaultJointPositions.size() != config.solver.joint_names.size()) {
      throw std::runtime_error("IK defaultJointPositions size must match solver.joint_names size");
    }
    return config.defaultJointPositions;
  }
  return std::vector<double>(config.solver.joint_names.size(), 0.0);
}

}  // namespace

PlacoWholeBodyIkReference::PlacoWholeBodyIkReference(PlacoWholeBodyIkReferenceConfig config,
                                                     const MpcRobotModelBase<scalar_t>& mpcRobotModel)
    : config_(std::move(config)), mpcRobotModelPtr_(&mpcRobotModel) {
  if (config_.rolloutTimeStep <= 0.0) {
    throw std::runtime_error("IK rolloutTimeStep must be positive");
  }
  if (config_.outputSamples < 2) {
    throw std::runtime_error("IK outputSamples must be at least 2");
  }

  auto configureArm = [this](ArmState& arm, const ArmIkReferenceConfig& config) {
    arm.enabled = config.enabled;
    arm.jointNames = config.solver.joint_names;
    arm.positions = defaultPositionsFor(config);
    arm.velocities.assign(arm.positions.size(), 0.0);

    for (const auto& jointName : arm.jointNames) {
      const auto it = mpcRobotModelPtr_->modelSettings.jointIndexMap.find(jointName);
      if (it == mpcRobotModelPtr_->modelSettings.jointIndexMap.end()) {
        arm.mpcIndices.push_back(static_cast<size_t>(-1));
      } else {
        arm.mpcIndices.push_back(it->second);
      }
    }

    if (arm.enabled) {
      arm.solver = std::make_unique<placo_arm_ik::PlacoArmIkSolver>(config.solver);
      arm.solver->setJointPositions(arm.positions);
    }
  };

  configureArm(leftArm_, config_.leftArm);
  configureArm(rightArm_, config_.rightArm);

  qIkNow_.setZero(mpcRobotModelPtr_->getJointDim());
  dqIkNow_.setZero(mpcRobotModelPtr_->getJointDim());
}

void PlacoWholeBodyIkReference::setArmFromMpcState(ArmState& arm, const vector_t& mpcJointAngles) const {
  for (size_t i = 0; i < arm.jointNames.size(); ++i) {
    if (arm.mpcIndices[i] != static_cast<size_t>(-1)) {
      arm.positions[i] = mpcJointAngles[arm.mpcIndices[i]];
    }
    arm.velocities[i] = 0.0;
  }
  if (arm.enabled) {
    arm.solver->setJointPositions(arm.positions);
  }
}

void PlacoWholeBodyIkReference::initializeFromMpcState(const vector_t& currentMpcState) {
  qIkNow_ = mpcRobotModelPtr_->getJointAngles(currentMpcState);
  dqIkNow_.setZero(mpcRobotModelPtr_->getJointDim());
  setArmFromMpcState(leftArm_, qIkNow_);
  setArmFromMpcState(rightArm_, qIkNow_);
  initialized_ = true;
}

void PlacoWholeBodyIkReference::setSolversFromMpcJointState(const vector_t& mpcJointAngles) {
  setArmFromMpcState(leftArm_, mpcJointAngles);
  setArmFromMpcState(rightArm_, mpcJointAngles);
}

void PlacoWholeBodyIkReference::integrateStep(ArmState& arm, const std::optional<Eigen::Affine3d>& target) {
  if (!arm.enabled || !arm.solver || !target.has_value()) {
    std::fill(arm.velocities.begin(), arm.velocities.end(), 0.0);
    return;
  }

  arm.solver->setTargetPose(*target);
  const auto previousPositions = arm.solver->jointPositions();
  arm.solver->step();
  arm.positions = arm.solver->jointPositions();

  for (size_t i = 0; i < arm.positions.size(); ++i) {
    arm.velocities[i] = (arm.positions[i] - previousPositions[i]) / config_.rolloutTimeStep;
  }
}

void PlacoWholeBodyIkReference::writeArmsToMpcVectors(vector_t& q, vector_t& dq) const {
  auto writeArm = [](const ArmState& arm, vector_t& qOut, vector_t& dqOut) {
    for (size_t i = 0; i < arm.jointNames.size(); ++i) {
      if (arm.mpcIndices[i] == static_cast<size_t>(-1)) {
        continue;
      }
      qOut[arm.mpcIndices[i]] = arm.positions[i];
      dqOut[arm.mpcIndices[i]] = arm.velocities[i];
    }
  };

  writeArm(leftArm_, q, dq);
  writeArm(rightArm_, q, dq);
}

void PlacoWholeBodyIkReference::advancePersistentState(scalar_t currentTime, const IkTargetPoses& targets) {
  if (currentTime <= lastUpdateTime_) {
    return;
  }

  scalar_t integrationTime = lastUpdateTime_;
  while (integrationTime + 0.5 * config_.rolloutTimeStep < currentTime) {
    integrateStep(leftArm_, targets.left);
    integrateStep(rightArm_, targets.right);
    writeArmsToMpcVectors(qIkNow_, dqIkNow_);
    integrationTime += config_.rolloutTimeStep;
  }

  lastUpdateTime_ = currentTime;
}

IkRolloutResult PlacoWholeBodyIkReference::compute(const vector_t& currentMpcState,
                                                   scalar_t currentTime,
                                                   scalar_t horizon,
                                                   const IkTargetPoses& targets) {
  if (horizon <= 0.0) {
    throw std::runtime_error("IK rollout horizon must be positive");
  }
  if (!initialized_) {
    initializeFromMpcState(currentMpcState);
    lastUpdateTime_ = currentTime;
  }

  advancePersistentState(currentTime, targets);

  const vector_t persistentQ = qIkNow_;
  const vector_t persistentDq = dqIkNow_;
  const std::vector<double> leftPersistentPositions = leftArm_.positions;
  const std::vector<double> rightPersistentPositions = rightArm_.positions;

  setSolversFromMpcJointState(persistentQ);

  IkRolloutResult result;
  result.timeTrajectory.reserve(config_.outputSamples);
  result.qTrajectory.reserve(config_.outputSamples);
  result.dqTrajectory.reserve(config_.outputSamples);

  vector_t rolloutQ = persistentQ;
  vector_t rolloutDq = persistentDq;
  scalar_t rolloutTime = currentTime;
  const scalar_t sampleDt = horizon / static_cast<scalar_t>(config_.outputSamples - 1);

  for (size_t sample = 0; sample < config_.outputSamples; ++sample) {
    const scalar_t sampleTime = currentTime + sampleDt * static_cast<scalar_t>(sample);
    while (rolloutTime + 0.5 * config_.rolloutTimeStep < sampleTime) {
      integrateStep(leftArm_, targets.left);
      integrateStep(rightArm_, targets.right);
      writeArmsToMpcVectors(rolloutQ, rolloutDq);
      rolloutTime += config_.rolloutTimeStep;
    }

    result.timeTrajectory.push_back(sampleTime);
    result.qTrajectory.push_back(rolloutQ);
    result.dqTrajectory.push_back(rolloutDq);
  }

  qIkNow_ = persistentQ;
  dqIkNow_ = persistentDq;
  leftArm_.positions = leftPersistentPositions;
  rightArm_.positions = rightPersistentPositions;
  setSolversFromMpcJointState(qIkNow_);

  return result;
}

}  // namespace ocs2::humanoid::ik_wb_mpc
