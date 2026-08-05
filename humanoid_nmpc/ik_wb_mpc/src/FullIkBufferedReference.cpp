#include "ik_wb_mpc/FullIkBufferedReference.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <utility>

#include <ocs2_core/misc/LoadData.h>
#include <humanoid_common_mpc/pinocchio_model/DynamicsHelperFunctions.h>

namespace ocs2::humanoid::ik_wb_mpc {
namespace {

scalar_t safeSampleDt(scalar_t hz) {
  if (hz <= 0.0) {
    throw std::runtime_error("FullIkBufferedReference frequency must be positive");
  }
  return 1.0 / hz;
}

scalar_t limitRateStep(scalar_t current, scalar_t target, scalar_t accelerationLimit, scalar_t dt) {
  if (accelerationLimit <= 0.0 || dt <= 0.0) {
    return target;
  }

  const scalar_t maxStep = accelerationLimit * dt;
  const scalar_t error = target - current;
  return current + std::clamp(error, -maxStep, maxStep);
}

}  // namespace

// ============================================================================
// Configuration
// ============================================================================

FullIkBufferedReferenceConfig FullIkBufferedReferenceConfig::load(const std::string& infoFile,
                                                                  const std::string& prefix,
                                                                  bool verbose) {
  FullIkBufferedReferenceConfig config;

  loadData::loadCppDataType(infoFile, prefix + ".pico_input_hz", config.picoInputHz);
  loadData::loadCppDataType(infoFile, prefix + ".ik_solver_hz", config.ikSolverHz);
  config.bufferSampleHz = config.picoInputHz;
  loadData::loadCppDataType(infoFile, prefix + ".buffer_sample_hz", config.bufferSampleHz);
  loadData::loadCppDataType(infoFile, prefix + ".mpc_sample_hz", config.mpcSampleHz);
  loadData::loadCppDataType(infoFile, prefix + ".buffer_duration", config.bufferDuration);
  loadData::loadCppDataType(infoFile, prefix + ".stale_timeout", config.staleTimeout);
  loadData::loadCppDataType(infoFile, prefix + ".hold_on_stale", config.holdOnStale);
  loadData::loadCppDataType(infoFile, prefix + ".base_velocity_accel_limit_vx", config.baseVelocityAccelerationLimit(0));
  loadData::loadCppDataType(infoFile, prefix + ".base_velocity_accel_limit_vy", config.baseVelocityAccelerationLimit(1));
  loadData::loadCppDataType(infoFile, prefix + ".base_velocity_accel_limit_height", config.baseVelocityAccelerationLimit(2));
  loadData::loadCppDataType(infoFile, prefix + ".base_velocity_accel_limit_yaw", config.baseVelocityAccelerationLimit(3));

  if (verbose) {
    std::cerr << "[FullIkBufferedReference] pico_input_hz=" << config.picoInputHz << " ik_solver_hz=" << config.ikSolverHz
              << " buffer_sample_hz=" << config.bufferSampleHz << " mpc_sample_hz=" << config.mpcSampleHz
              << " buffer_duration=" << config.bufferDuration
              << " stale_timeout=" << config.staleTimeout << " hold_on_stale=" << config.holdOnStale
              << " base_velocity_accel_limit=(" << config.baseVelocityAccelerationLimit.transpose() << ")" << std::endl;
  }

  config.validate();
  return config;
}

void FullIkBufferedReferenceConfig::validate() const {
  if (picoInputHz <= 0.0 || ikSolverHz <= 0.0 || bufferSampleHz <= 0.0 || mpcSampleHz <= 0.0) {
    throw std::runtime_error("FullIkBufferedReferenceConfig frequencies must be positive");
  }
  if (bufferDuration <= 0.0 || staleTimeout < 0.0) {
    throw std::runtime_error("FullIkBufferedReferenceConfig buffer duration must be positive and stale timeout non-negative");
  }
  for (Eigen::Index i = 0; i < baseVelocityAccelerationLimit.size(); ++i) {
    if (baseVelocityAccelerationLimit(i) < 0.0) {
      throw std::runtime_error("FullIkBufferedReferenceConfig base velocity acceleration limits must be non-negative");
    }
  }
}

bool FullIkBufferedReferenceConfig::hasBaseVelocityAccelerationLimit() const {
  return (baseVelocityAccelerationLimit.array() > 0.0).any();
}

// ============================================================================
// Lifecycle
// ============================================================================

FullIkBufferedReference::FullIkBufferedReference(FullIkBufferedReferenceConfig config,
                                                 full_ik_solver::FullIkConfig fullIkConfig,
                                                 std::vector<std::string> mpcJointNames)
    : config_(std::move(config)),
      fullIkConfig_(std::move(fullIkConfig)),
      mpcJointNames_(std::move(mpcJointNames)) {
  config_.validate();
  fullIkConfig_.solver_thread_hz = config_.ikSolverHz;
  buildJointLookup();
  solver_ = std::make_unique<full_ik_solver::FullIkSolver>(fullIkConfig_);
}

FullIkBufferedReference::~FullIkBufferedReference() {
  stop();
}

void FullIkBufferedReference::start() {
  bool expected = false;
  if (!running_.compare_exchange_strong(expected, true)) {
    return;
  }

  solver_->start();
  bufferThread_ = std::thread([this]() { bufferLoop(); });
}

void FullIkBufferedReference::stop() {
  bool expected = true;
  if (!running_.compare_exchange_strong(expected, false)) {
    return;
  }

  if (bufferThread_.joinable()) {
    bufferThread_.join();
  }
  if (solver_ != nullptr) {
    solver_->stop();
  }
}

// ============================================================================
// Input And Sampling API
// ============================================================================

void FullIkBufferedReference::pushPicoCommand(const FullIkPicoCommand& command) {
  FullIkPicoCommand next = command;
  next.ikInput.time = command.mpcTime;
  next.valid = true;

  {
    std::lock_guard<std::mutex> lock(mutex_);
    latestCommand_ = next;
  }

  solver_->setInput(next.ikInput);
}

std::optional<FullIkReferenceSample> FullIkBufferedReference::latestSample() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (buffer_.empty()) {
    return std::nullopt;
  }
  return buffer_.back();
}

vector4_t FullIkBufferedReference::latestBaseVelocityCommand() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!latestCommand_.valid) {
    return vector4_t::Zero();
  }
  return latestCommand_.baseVelocityCommand;
}

std::string FullIkBufferedReference::latestStatus() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return latestStatus_;
}

FullIkReferenceTrajectory FullIkBufferedReference::sampleTrajectory(scalar_t initTime, scalar_t horizon, scalar_t sampleDt) const {
  if (horizon <= 0.0 || sampleDt <= 0.0) {
    throw std::runtime_error("sampleTrajectory requires positive horizon and sampleDt");
  }

  FullIkReferenceTrajectory trajectory;
  const size_t sampleCount = static_cast<size_t>(std::ceil(horizon / sampleDt)) + 1;
  trajectory.timeTrajectory.reserve(sampleCount);
  trajectory.qTrajectory.reserve(sampleCount);
  trajectory.dqTrajectory.reserve(sampleCount);
  trajectory.basePoseTrajectory.reserve(sampleCount);
  trajectory.baseVelocityCommands.reserve(sampleCount);
  trajectory.validSamples.reserve(sampleCount);

  for (size_t i = 0; i < sampleCount; ++i) {
    const scalar_t sampleTime = initTime + static_cast<scalar_t>(i) * sampleDt;
    const FullIkReferenceSample sample = holdOrInterpolate(sampleTime);

    trajectory.timeTrajectory.push_back(sampleTime);
    trajectory.qTrajectory.push_back(sample.q);
    trajectory.dqTrajectory.push_back(sample.dq);
    trajectory.basePoseTrajectory.push_back(sample.basePose);
    trajectory.baseVelocityCommands.push_back(sample.baseVelocityCommand);
    trajectory.validSamples.push_back(sample.valid);
    trajectory.valid = trajectory.valid || sample.valid;
    trajectory.status = sample.status;
  }

  return trajectory;
}

// ============================================================================
// Joint Mapping
// ============================================================================

void FullIkBufferedReference::buildJointLookup() {
  jointLookup_.clear();
  jointLookup_.reserve(mpcJointNames_.size());

  for (const std::string& jointName : mpcJointNames_) {
    JointLookup lookup;

    for (const full_ik_solver::Side side : full_ik_solver::allSides()) {
      const std::vector<std::string>& armNames = fullIkConfig_.armParams(side).joint_names;
      const std::vector<std::string>::const_iterator armIt = std::find(armNames.begin(), armNames.end(), jointName);
      if (armIt != armNames.end()) {
        lookup.source = JointSource::Arm;
        lookup.side = side;
        lookup.index = static_cast<size_t>(std::distance(armNames.begin(), armIt));
        lookup.velocityLimit = fullIkConfig_.armParams(side).joint_velocity_limit;
      }

      const std::vector<std::string>& legNames = fullIkConfig_.legParams(side).joint_names;
      const std::vector<std::string>::const_iterator legIt = std::find(legNames.begin(), legNames.end(), jointName);
      if (legIt != legNames.end()) {
        lookup.source = JointSource::Leg;
        lookup.side = side;
        lookup.index = static_cast<size_t>(std::distance(legNames.begin(), legIt));
        lookup.velocityLimit =
            fullIkConfig_.legParams(side).enforce_velocity_limits ? fullIkConfig_.legParams(side).joint_velocity_limit : 0.0;
      }
    }

    jointLookup_.push_back(lookup);
  }
}

// ============================================================================
// Buffer Worker
// ============================================================================

void FullIkBufferedReference::bufferLoop() {
  const std::chrono::duration<double> period(safeSampleDt(config_.bufferSampleHz));

  while (running_.load()) {
    std::this_thread::sleep_for(period);

    const std::optional<full_ik_solver::FullIkOutput> output = solver_->latestOutput();
    if (!output.has_value()) {
      continue;
    }

    FullIkPicoCommand command;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      command = latestCommand_;
    }

    if (!command.valid) {
      continue;
    }

    commitLatestOutput(command.mpcTime, output.value(), command.baseVelocityCommand);
  }
}

void FullIkBufferedReference::commitLatestOutput(scalar_t sampleTime,
                                                 const full_ik_solver::FullIkOutput& output,
                                                 const vector4_t& baseVelocityCommand) {
  scalar_t adjustedSampleTime = sampleTime;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!buffer_.empty() && adjustedSampleTime <= buffer_.back().time) {
      adjustedSampleTime = buffer_.back().time + safeSampleDt(config_.bufferSampleHz);
    }
  }

  const vector4_t limitedBaseVelocityCommand = limitBaseVelocityCommand(baseVelocityCommand, adjustedSampleTime);
  FullIkReferenceSample sample = makeSample(adjustedSampleTime, output, limitedBaseVelocityCommand);

  if (!sample.valid) {
    std::lock_guard<std::mutex> lock(mutex_);
    latestStatus_ = sample.status;
    return;
  }

  {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool velocityLimited = clampJointVelocities(sample);
    if (velocityLimited) {
      sample.status = sample.status.empty() ? "velocity limited" : sample.status + ", velocity limited";
    }

    buffer_.push_back(std::move(sample));
    latestStatus_ = buffer_.back().status;
    trimBuffer();
  }
}

vector4_t FullIkBufferedReference::limitBaseVelocityCommand(const vector4_t& targetCommand, scalar_t sampleTime) {
  if (!config_.hasBaseVelocityAccelerationLimit()) {
    return targetCommand;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  scalar_t previousSampleTime = sampleTime - safeSampleDt(config_.bufferSampleHz);
  if (!buffer_.empty()) {
    previousSampleTime = buffer_.back().time;
  }
  const scalar_t dt = std::max(sampleTime - previousSampleTime, static_cast<scalar_t>(1.0e-6));

  const vector4_t currentCommand = hasLimitedBaseVelocityCommand_ ? limitedBaseVelocityCommand_ : vector4_t::Zero();
  vector4_t limitedCommand = targetCommand;
  for (Eigen::Index i = 0; i < limitedCommand.size(); ++i) {
    limitedCommand(i) = limitRateStep(currentCommand(i), targetCommand(i), config_.baseVelocityAccelerationLimit(i), dt);
  }

  limitedBaseVelocityCommand_ = limitedCommand;
  hasLimitedBaseVelocityCommand_ = true;
  return limitedCommand;
}

bool FullIkBufferedReference::clampJointVelocities(FullIkReferenceSample& sample) const {
  bool limited = false;
  for (Eigen::Index i = 0; i < sample.dq.size() && i < static_cast<Eigen::Index>(jointLookup_.size()); ++i) {
    const scalar_t velocityLimit = jointLookup_[static_cast<size_t>(i)].velocityLimit;
    if (velocityLimit <= 0.0) {
      continue;
    }

    const scalar_t limitedVelocity = std::clamp(sample.dq[i], -velocityLimit, velocityLimit);
    if (limitedVelocity != sample.dq[i]) {
      sample.dq[i] = limitedVelocity;
      limited = true;
    }
  }
  return limited;
}

FullIkReferenceSample FullIkBufferedReference::makeSample(scalar_t sampleTime,
                                                          const full_ik_solver::FullIkOutput& output,
                                                          const vector4_t& baseVelocityCommand) const {
  FullIkReferenceSample sample;
  sample.time = sampleTime;
  sample.q = vector_t::Zero(static_cast<Eigen::Index>(mpcJointNames_.size()));
  sample.dq = vector_t::Zero(static_cast<Eigen::Index>(mpcJointNames_.size()));
  sample.basePose = basePoseVector(output.base_target);
  sample.baseVelocityCommand = baseVelocityCommand;
  sample.status = output.status;

  for (size_t i = 0; i < jointLookup_.size(); ++i) {
    const JointLookup& lookup = jointLookup_[i];
    if (lookup.source == JointSource::Arm && lookup.index < output.armPositions(lookup.side).size()) {
      sample.q[static_cast<Eigen::Index>(i)] = output.armPositions(lookup.side)[lookup.index];
      if (lookup.index < output.armVelocities(lookup.side).size()) {
        sample.dq[static_cast<Eigen::Index>(i)] = output.armVelocities(lookup.side)[lookup.index];
      }
    } else if (lookup.source == JointSource::Leg && lookup.index < output.legPositions(lookup.side).size()) {
      sample.q[static_cast<Eigen::Index>(i)] = output.legPositions(lookup.side)[lookup.index];
      if (lookup.index < output.legVelocities(lookup.side).size()) {
        sample.dq[static_cast<Eigen::Index>(i)] = output.legVelocities(lookup.side)[lookup.index];
      }
    }
  }

  sample.valid = isFinite(sample.q) && isFinite(sample.dq);
  if (!sample.valid) {
    sample.status = "rejected: non-finite IK reference sample";
  }
  return sample;
}

void FullIkBufferedReference::trimBuffer() {
  if (buffer_.empty()) {
    return;
  }

  const scalar_t keepAfter = buffer_.back().time - config_.bufferDuration;
  while (buffer_.size() > 1 && buffer_.front().time < keepAfter) {
    buffer_.pop_front();
  }
}

// ============================================================================
// Buffer Sampling
// ============================================================================

FullIkReferenceSample FullIkBufferedReference::holdOrInterpolate(scalar_t sampleTime) const {
  std::lock_guard<std::mutex> lock(mutex_);

  if (buffer_.empty()) {
    FullIkReferenceSample empty;
    empty.time = sampleTime;
    empty.q = vector_t::Zero(static_cast<Eigen::Index>(mpcJointNames_.size()));
    empty.dq = vector_t::Zero(static_cast<Eigen::Index>(mpcJointNames_.size()));
    empty.status = "no IK buffer sample";
    return empty;
  }

  const FullIkReferenceSample& latest = buffer_.back();
  if (sampleTime >= latest.time || buffer_.size() == 1 || config_.holdOnStale) {
    FullIkReferenceSample held = latest;
    held.time = sampleTime;
    held.valid = latest.valid && (std::abs(sampleTime - latest.time) <= config_.staleTimeout || config_.holdOnStale);
    return held;
  }

  const std::deque<FullIkReferenceSample>::const_iterator upper =
      std::lower_bound(buffer_.begin(), buffer_.end(), sampleTime, [](const FullIkReferenceSample& sample, scalar_t time) {
        return sample.time < time;
      });
  if (upper == buffer_.begin()) {
    FullIkReferenceSample held = buffer_.front();
    held.time = sampleTime;
    return held;
  }

  const FullIkReferenceSample& next = *upper;
  const FullIkReferenceSample& prev = *(upper - 1);
  const scalar_t alpha = (sampleTime - prev.time) / std::max(next.time - prev.time, static_cast<scalar_t>(1.0e-6));

  FullIkReferenceSample interpolated = prev;
  interpolated.time = sampleTime;
  interpolated.q = (1.0 - alpha) * prev.q + alpha * next.q;
  interpolated.dq = (1.0 - alpha) * prev.dq + alpha * next.dq;
  interpolated.basePose = (1.0 - alpha) * prev.basePose + alpha * next.basePose;
  interpolated.baseVelocityCommand = (1.0 - alpha) * prev.baseVelocityCommand + alpha * next.baseVelocityCommand;
  interpolated.valid = prev.valid && next.valid;
  return interpolated;
}

// ============================================================================
// Validation Helpers
// ============================================================================

bool FullIkBufferedReference::isFinite(const vector_t& value) {
  for (Eigen::Index i = 0; i < value.size(); ++i) {
    if (!std::isfinite(value[i])) {
      return false;
    }
  }
  return true;
}

vector6_t FullIkBufferedReference::basePoseVector(const Eigen::Affine3d& base) {
  vector6_t pose = vector6_t::Zero();
  pose.head<3>() = base.translation().cast<scalar_t>();
  const quaternion_t rotation(base.linear().cast<scalar_t>());
  pose.tail<3>() = quaternionToEulerZYX(rotation);
  return pose;
}

}  // namespace ocs2::humanoid::ik_wb_mpc
