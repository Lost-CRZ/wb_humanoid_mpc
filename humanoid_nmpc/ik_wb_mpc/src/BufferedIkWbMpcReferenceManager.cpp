#include "ik_wb_mpc/BufferedIkWbMpcReferenceManager.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>

#include <boost/property_tree/info_parser.hpp>
#include <boost/property_tree/ptree.hpp>
#include <humanoid_common_mpc/gait/MotionPhaseDefinition.h>
#include <ocs2_core/misc/LoadData.h>
#include <rclcpp/rclcpp.hpp>

namespace ocs2::humanoid::ik_wb_mpc {
namespace {

scalar_t checkedSampleDt(scalar_t hz) {
  if (hz <= 0.0) {
    throw std::runtime_error("BufferedIkWbMpcReferenceManager sample frequency must be positive");
  }
  return 1.0 / hz;
}

vector_t resizeOrZero(const vector_t& value, Eigen::Index expectedSize) {
  vector_t output = vector_t::Zero(expectedSize);
  const Eigen::Index copySize = std::min(value.size(), expectedSize);
  if (copySize > 0) {
    output.head(copySize) = value.head(copySize);
  }
  return output;
}

vector_t stateSegmentOrZero(const vector_t& state, Eigen::Index start, Eigen::Index size) {
  vector_t output = vector_t::Zero(size);
  if (start < 0 || start >= state.size() || size <= 0) {
    return output;
  }

  const Eigen::Index copySize = std::min(size, state.size() - start);
  output.head(copySize) = state.segment(start, copySize);
  return output;
}

scalar_t wrappedAngleError(scalar_t lhs, scalar_t rhs) {
  const scalar_t difference = lhs - rhs;
  return std::atan2(std::sin(difference), std::cos(difference));
}

std::string trim(std::string value) {
  const auto isNotSpace = [](unsigned char c) { return !std::isspace(c); };
  value.erase(value.begin(), std::find_if(value.begin(), value.end(), isNotSpace));
  value.erase(std::find_if(value.rbegin(), value.rend(), isNotSpace).base(), value.end());
  return value;
}

std::string lowerCopy(std::string value) {
  std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return value;
}

std::vector<std::string> splitStatusLines(const std::string& status) {
  std::vector<std::string> lines;
  std::stringstream stream(status);
  std::string item;
  while (std::getline(stream, item, ';')) {
    item = trim(std::move(item));
    if (!item.empty()) {
      lines.push_back(std::move(item));
    }
  }
  return lines;
}

std::string colorStatusLine(const std::string& line) {
  constexpr const char* kGreen = "\033[32m";
  constexpr const char* kRed = "\033[31m";
  constexpr const char* kReset = "\033[0m";

  const std::string lower = lowerCopy(line);
  if (lower.find("reject") != std::string::npos) {
    return std::string(kRed) + line + kReset;
  }
  if (lower.find("accept") != std::string::npos) {
    return std::string(kGreen) + line + kReset;
  }
  return line;
}

std::string formatStatusBlock(const std::string& status) {
  const std::vector<std::string> lines = splitStatusLines(status);
  if (lines.empty()) {
    return "  status: none";
  }

  std::ostringstream stream;
  stream << "  status:";
  for (const std::string& line : lines) {
    stream << "\n    - " << colorStatusLine(line);
  }
  return stream.str();
}

}  // namespace

// ============================================================================
// Configuration
// ============================================================================

BufferedIkWbMpcReferenceManagerConfig BufferedIkWbMpcReferenceManagerConfig::loadConfig(const std::string& infoFile,
                                                                                        const std::string& prefix,
                                                                                        bool verbose) {
  BufferedIkWbMpcReferenceManagerConfig config;

  loadData::loadCppDataType(infoFile, prefix + ".mpc_sample_hz", config.mpcSampleHz);
  loadData::loadCppDataType(infoFile, prefix + ".integrate_base_velocity", config.integrateBaseVelocity);
  loadData::loadCppDataType(infoFile, prefix + ".print_tracking_metrics", config.printTrackingMetrics);
  loadData::loadCppDataType(infoFile, prefix + ".tracking_print_period", config.trackingPrintPeriod);

  boost::property_tree::ptree pt;
  boost::property_tree::read_info(infoFile, pt);
  loadData::loadPtreeValue(pt, config.startupMaxBasePositionError, prefix + ".startup_max_base_position_error", verbose);
  loadData::loadPtreeValue(pt, config.startupMaxJointRmse, prefix + ".startup_max_joint_rmse", verbose);
  loadData::loadPtreeValue(pt, config.zeroCommandReferenceGate, prefix + ".zero_command_reference_gate", verbose);

  if (verbose) {
    std::cerr << "[BufferedIkWbMpcReferenceManager] mpc_sample_hz=" << config.mpcSampleHz
              << " integrate_base_velocity=" << config.integrateBaseVelocity
              << " print_tracking_metrics=" << config.printTrackingMetrics
              << " tracking_print_period=" << config.trackingPrintPeriod
              << " startup_max_base_position_error=" << config.startupMaxBasePositionError
              << " startup_max_joint_rmse=" << config.startupMaxJointRmse
              << " zero_command_reference_gate=" << config.zeroCommandReferenceGate << std::endl;
  }

  config.validate();
  return config;
}

void BufferedIkWbMpcReferenceManagerConfig::validate() const {
  if (mpcSampleHz <= 0.0) {
    throw std::runtime_error("BufferedIkWbMpcReferenceManagerConfig mpcSampleHz must be positive");
  }
  if (trackingPrintPeriod <= 0.0) {
    throw std::runtime_error("BufferedIkWbMpcReferenceManagerConfig trackingPrintPeriod must be positive");
  }
  if (startupMaxBasePositionError < 0.0 || startupMaxJointRmse < 0.0 || zeroCommandReferenceGate < 0.0) {
    throw std::runtime_error("BufferedIkWbMpcReferenceManagerConfig startup gates must be non-negative");
  }
}

// ============================================================================
// Lifecycle
// ============================================================================

BufferedIkWbMpcReferenceManager::BufferedIkWbMpcReferenceManager(std::shared_ptr<GaitSchedule> gaitSchedulePtr,
                                                                 std::shared_ptr<SwingTrajectoryPlanner> swingTrajectoryPtr,
                                                                 const PinocchioInterface& pinocchioInterface,
                                                                 const MpcRobotModelBase<scalar_t>& mpcRobotModel,
                                                                 std::shared_ptr<FullIkBufferedReference> fullIkReferencePtr,
                                                                 BufferedIkWbMpcReferenceManagerConfig config)
    : SwitchedModelReferenceManager(std::move(gaitSchedulePtr), std::move(swingTrajectoryPtr), pinocchioInterface, mpcRobotModel),
      fullIkReferencePtr_(std::move(fullIkReferencePtr)),
      config_(std::move(config)) {
  if (fullIkReferencePtr_ == nullptr) {
    throw std::invalid_argument("fullIkReferencePtr must not be null");
  }
  config_.validate();
}

// ============================================================================
// OCS2 Reference Hook
// ============================================================================

void BufferedIkWbMpcReferenceManager::modifyReferences(scalar_t initTime,
                                                       scalar_t finalTime,
                                                       const vector_t& initState,
                                                       size_t initMode,
                                                       TargetTrajectories& targetTrajectories,
                                                       ModeSchedule& modeSchedule) {
  (void)initMode;

  const scalar_t horizon = std::max(finalTime - initTime, static_cast<scalar_t>(1.0e-3));
  const scalar_t sampleDt = checkedSampleDt(config_.mpcSampleHz);
  const FullIkReferenceTrajectory ikTrajectory = fullIkReferencePtr_->sampleTrajectory(initTime, horizon, sampleDt);

  modeSchedule = makeAllStanceSchedule(initTime, finalTime);
  modeSchedule_ = modeSchedule;

  targetTrajectories = makeTargetTrajectories(initTime, horizon, initState, ikTrajectory);
  printTrackingMetric(initTime, computeTrackingMetric(initState, targetTrajectories, ikTrajectory));

  previousGroundHeightEstimate_ = 0.0;
  swingTrajectoryPtr_->update(modeSchedule, 0.0);
}

// ============================================================================
// Schedule Assembly
// ============================================================================

ModeSchedule BufferedIkWbMpcReferenceManager::makeAllStanceSchedule(scalar_t initTime, scalar_t finalTime) const {
  const scalar_t horizon = std::max(finalTime - initTime, static_cast<scalar_t>(1.0e-3));
  const scalar_t schedulePadding = std::max(horizon, static_cast<scalar_t>(1.0e-3));
  return ModeSchedule({initTime - schedulePadding, finalTime + schedulePadding}, {STANCE, STANCE, STANCE});
}

// ============================================================================
// Target Trajectory Assembly
// ============================================================================

TargetTrajectories BufferedIkWbMpcReferenceManager::makeTargetTrajectories(scalar_t initTime,
                                                                           scalar_t horizon,
                                                                           const vector_t& initState,
                                                                           const FullIkReferenceTrajectory& ikTrajectory) const {
  (void)initTime;
  (void)horizon;

  const Eigen::Index jointDim = static_cast<Eigen::Index>(mpcRobotModelPtr_->getJointDim());
  const vector6_t initialBasePose = mpcRobotModelPtr_->getBasePose(initState);
  const vector_t initialQ = stateSegmentOrZero(initState, 6, jointDim);
  const vector_t initialDq = stateSegmentOrZero(initState, 12 + jointDim, jointDim);

  vector_array_t stateTrajectory;
  vector_array_t inputTrajectory;
  stateTrajectory.reserve(ikTrajectory.timeTrajectory.size());
  inputTrajectory.reserve(ikTrajectory.timeTrajectory.size());

  for (size_t i = 0; i < ikTrajectory.timeTrajectory.size(); ++i) {
    bool useIkSample = i < ikTrajectory.validSamples.size() && ikTrajectory.validSamples[i];

    vector6_t basePose = initialBasePose;
    if (config_.integrateBaseVelocity) {
      basePose = integrateBasePose(initialBasePose, ikTrajectory.timeTrajectory, ikTrajectory.baseVelocityCommands, i);
    }

    const vector_t sampleQ = useIkSample && i < ikTrajectory.qTrajectory.size() ? resizeOrZero(ikTrajectory.qTrajectory[i], jointDim) : initialQ;
    if (useIkSample && !startupReferenceAccepted_ && i < ikTrajectory.basePoseTrajectory.size()) {
      const vector4_t command = i < ikTrajectory.baseVelocityCommands.size() ? ikTrajectory.baseVelocityCommands[i] : vector4_t::Zero();
      useIkSample = acceptStartupSample(initialBasePose, initialQ, ikTrajectory.basePoseTrajectory[i], sampleQ, command);
      startupReferenceAccepted_ = useIkSample;
    }
    if (useIkSample && i < ikTrajectory.basePoseTrajectory.size()) {
      basePose(2) = ikTrajectory.basePoseTrajectory[i](2);
      basePose(4) = ikTrajectory.basePoseTrajectory[i](4);
      basePose(5) = ikTrajectory.basePoseTrajectory[i](5);
    }

    vector6_t baseVelocity = vector6_t::Zero();
    if (i < ikTrajectory.baseVelocityCommands.size()) {
      const vector4_t& command = ikTrajectory.baseVelocityCommands[i];
      const scalar_t yaw = basePose(3);
      baseVelocity(0) = std::cos(yaw) * command(0) - std::sin(yaw) * command(1);
      baseVelocity(1) = std::sin(yaw) * command(0) + std::cos(yaw) * command(1);
      baseVelocity(3) = command(3);
    }

    const vector_t q = useIkSample ? sampleQ : initialQ;
    const vector_t dq = useIkSample && i < ikTrajectory.dqTrajectory.size() ? resizeOrZero(ikTrajectory.dqTrajectory[i], jointDim) : initialDq;

    stateTrajectory.push_back(makeTargetState(basePose, baseVelocity, q, dq));
    inputTrajectory.push_back(vector_t::Zero(mpcRobotModelPtr_->getInputDim()));
  }

  return TargetTrajectories(ikTrajectory.timeTrajectory, std::move(stateTrajectory), std::move(inputTrajectory));
}

// ============================================================================
// Reference Tracking Monitor
// ============================================================================

BufferedIkWbMpcReferenceManager::ReferenceTrackingMetric BufferedIkWbMpcReferenceManager::computeTrackingMetric(
    const vector_t& initState,
    const TargetTrajectories& targetTrajectories,
    const FullIkReferenceTrajectory& ikTrajectory) const {
  ReferenceTrackingMetric metric;
  metric.sampleCount = ikTrajectory.timeTrajectory.size();

  if (targetTrajectories.stateTrajectory.empty()) {
    return metric;
  }

  const Eigen::Index jointDim = static_cast<Eigen::Index>(mpcRobotModelPtr_->getJointDim());
  const vector_t& targetState = targetTrajectories.stateTrajectory.front();
  const vector6_t initialBasePose = mpcRobotModelPtr_->getBasePose(initState);
  const vector6_t targetBasePose = stateSegmentOrZero(targetState, 0, 6);
  const vector6_t targetBaseVelocity = stateSegmentOrZero(targetState, 6 + jointDim, 6);

  metric.basePositionError = (targetBasePose.head<3>() - initialBasePose.head<3>()).norm();
  metric.baseHeightError = targetBasePose(2) - initialBasePose(2);
  metric.currentBaseHeight = initialBasePose(2);
  metric.targetBaseHeight = targetBasePose(2);
  metric.yawError = std::abs(wrappedAngleError(targetBasePose(3), initialBasePose(3)));
  metric.targetVelocityX = targetBaseVelocity(0);
  metric.targetVelocityY = targetBaseVelocity(1);
  metric.targetYawRate = targetBaseVelocity(3);
  metric.ikStatus = ikTrajectory.status;

  const vector_t initialQ = stateSegmentOrZero(initState, 6, jointDim);
  const vector_t targetQ = stateSegmentOrZero(targetState, 6, jointDim);
  if (jointDim > 0) {
    metric.jointRmse = std::sqrt((targetQ - initialQ).squaredNorm() / static_cast<scalar_t>(jointDim));
  }

  if (!ikTrajectory.baseVelocityCommands.empty()) {
    const vector4_t& command = ikTrajectory.baseVelocityCommands.front();
    metric.velocityCommandNorm = std::sqrt(command(0) * command(0) + command(1) * command(1) + command(3) * command(3));
  }

  size_t validCount = 0;
  for (bool valid : ikTrajectory.validSamples) {
    if (valid) {
      ++validCount;
    }
  }
  if (!ikTrajectory.validSamples.empty()) {
    metric.validSampleRatio = static_cast<scalar_t>(validCount) / static_cast<scalar_t>(ikTrajectory.validSamples.size());
  }

  return metric;
}

void BufferedIkWbMpcReferenceManager::printTrackingMetric(scalar_t initTime, const ReferenceTrackingMetric& metric) const {
  if (!config_.printTrackingMetrics) {
    return;
  }
  if (initTime - lastTrackingPrintTime_ < config_.trackingPrintPeriod) {
    return;
  }

  lastTrackingPrintTime_ = initTime;
  const std::string statusBlock = formatStatusBlock(metric.ikStatus);
  RCLCPP_INFO(rclcpp::get_logger("buffered_ik_wb_mpc_reference_manager"),
              "mpc reference tracking:\n"
              "  base_pos_err=%.4f base_z=%.4f->%.4f dz=%.4f yaw_err=%.4f\n"
              "  target_base_vel=(%.4f %.4f %.4f) joint_rmse=%.4f cmd_norm=%.4f ik_valid=%.0f%% samples=%zu\n"
              "%s",
              metric.basePositionError, metric.currentBaseHeight, metric.targetBaseHeight, metric.baseHeightError, metric.yawError,
              metric.targetVelocityX, metric.targetVelocityY, metric.targetYawRate, metric.jointRmse, metric.velocityCommandNorm,
              100.0 * metric.validSampleRatio, metric.sampleCount, statusBlock.c_str());
}

vector6_t BufferedIkWbMpcReferenceManager::integrateBasePose(const vector6_t& initialPose,
                                                             const scalar_array_t& times,
                                                             const std::vector<vector4_t>& velocityCommands,
                                                             size_t sampleIndex) const {
  vector6_t pose = initialPose;
  const size_t boundedIndex = std::min(sampleIndex, times.size() - 1);

  for (size_t i = 1; i <= boundedIndex && i < velocityCommands.size(); ++i) {
    const scalar_t dt = std::max(times[i] - times[i - 1], static_cast<scalar_t>(0.0));
    const vector4_t& command = velocityCommands[i - 1];
    const scalar_t yaw = pose(3);

    pose(0) += (std::cos(yaw) * command(0) - std::sin(yaw) * command(1)) * dt;
    pose(1) += (std::sin(yaw) * command(0) + std::cos(yaw) * command(1)) * dt;
    pose(3) += command(3) * dt;
  }

  return pose;
}

bool BufferedIkWbMpcReferenceManager::acceptStartupSample(const vector6_t& initialBasePose,
                                                         const vector_t& initialQ,
                                                         const vector6_t& sampleBasePose,
                                                         const vector_t& sampleQ,
                                                         const vector4_t& command) const {
  const scalar_t commandNorm = std::sqrt(command(0) * command(0) + command(1) * command(1) + command(3) * command(3));
  if (commandNorm > config_.zeroCommandReferenceGate) {
    return true;
  }

  const scalar_t basePositionError = (sampleBasePose.head<3>() - initialBasePose.head<3>()).norm();
  scalar_t jointRmse = 0.0;
  if (initialQ.size() > 0 && sampleQ.size() == initialQ.size()) {
    jointRmse = std::sqrt((sampleQ - initialQ).squaredNorm() / static_cast<scalar_t>(initialQ.size()));
  }

  return basePositionError <= config_.startupMaxBasePositionError && jointRmse <= config_.startupMaxJointRmse;
}

vector_t BufferedIkWbMpcReferenceManager::makeTargetState(const vector6_t& basePose,
                                                          const vector6_t& baseVelocity,
                                                          const vector_t& q,
                                                          const vector_t& dq) const {
  vector_t targetState = vector_t::Zero(mpcRobotModelPtr_->getStateDim());
  targetState << basePose, q, baseVelocity, dq;
  return targetState;
}

}  // namespace ocs2::humanoid::ik_wb_mpc
