#pragma once

#include <atomic>
#include <deque>
#include <mutex>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Core>

#include <humanoid_common_mpc/common/Types.h>
#include <full_ik_solver/common.hpp>
#include <full_ik_solver/full_ik_solver.hpp>

namespace ocs2::humanoid::ik_wb_mpc {

/**
 * External timing and buffer configuration for the independent IK reference.
 *
 * Input:
 * - Values loaded from task/reference .info files by the owning MPC node.
 *
 * Output:
 * - Validated configuration used by FullIkBufferedReference.
 *
 * Main API:
 * - load(): construct the config from an .info file.
 */
struct FullIkBufferedReferenceConfig {
  scalar_t picoInputHz = 50.0;
  scalar_t ikSolverHz = 100.0;
  scalar_t bufferSampleHz = 50.0;
  scalar_t mpcSampleHz = 60.0;
  scalar_t bufferDuration = 2.0;
  scalar_t staleTimeout = 0.25;
  bool holdOnStale = true;
  vector4_t baseVelocityAccelerationLimit = vector4_t::Zero();

  static FullIkBufferedReferenceConfig load(const std::string& infoFile, const std::string& prefix, bool verbose);
  void validate() const;
  bool hasBaseVelocityAccelerationLimit() const;
};

/**
 * ROS-independent snapshot produced from the combined Pico command stream.
 *
 * Input:
 * - FullIkInput carries posture buttons, joint seeds, and hand/elbow targets.
 * - baseVelocityCommand is the joystick command consumed by the reference manager.
 * - mpcTime is the controller time assigned at the transport boundary.
 *
 * Output:
 * - Stored as the latest command for the independent IK worker and base-reference sampler.
 */
struct FullIkPicoCommand {
  full_ik_solver::FullIkInput ikInput;
  vector4_t baseVelocityCommand = vector4_t::Zero();
  scalar_t mpcTime = 0.0;
  bool valid = false;
};

/**
 * Dense IK reference sample stored in the ring buffer.
 *
 * q and dq follow ModelSettings::mpcModelJointNames order. Joints not solved by
 * the full IK layer are filled from the previous sample or zero during startup.
 * IK-owned joints are exported through the same configured velocity limits that
 * bound the arm/leg IK solver step.
 */
struct FullIkReferenceSample {
  scalar_t time = 0.0;
  vector_t q = vector_t::Zero(0);
  vector_t dq = vector_t::Zero(0);
  vector6_t basePose = vector6_t::Zero();
  vector4_t baseVelocityCommand = vector4_t::Zero();
  bool valid = false;
  std::string status;
};

struct FullIkReferenceTrajectory {
  std::vector<scalar_t> timeTrajectory;
  vector_array_t qTrajectory;
  vector_array_t dqTrajectory;
  std::vector<vector6_t> basePoseTrajectory;
  std::vector<vector4_t> baseVelocityCommands;
  std::vector<bool> validSamples;
  bool valid = false;
  std::string status;
};

/**
 * FullIkBufferedReference owns the always-running full IK reference worker.
 *
 * Input:
 * - FullIkPicoCommand snapshots from the ROS interface layer.
 * - Current MPC sampling requests from the reference manager.
 *
 * Output:
 * - A dense q/dq/base reference trajectory sampled by MPC time.
 *
 * Main API:
 * - start()/stop() manage the full IK and buffer worker threads.
 * - pushPicoCommand() updates the latest command snapshot.
 * - sampleTrajectory() samples the ring buffer over a requested MPC horizon.
 *
 * Target/core function:
 * - bufferLoop() periodically samples accepted FullIkSolver output and commits
 *   finite candidate references into a bounded ring buffer.
 */
class FullIkBufferedReference {
 public:
  FullIkBufferedReference(FullIkBufferedReferenceConfig config,
                          full_ik_solver::FullIkConfig fullIkConfig,
                          std::vector<std::string> mpcJointNames);
  ~FullIkBufferedReference();

  FullIkBufferedReference(const FullIkBufferedReference&) = delete;
  FullIkBufferedReference& operator=(const FullIkBufferedReference&) = delete;

  void start();
  void stop();

  void pushPicoCommand(const FullIkPicoCommand& command);
  FullIkReferenceTrajectory sampleTrajectory(scalar_t initTime, scalar_t horizon, scalar_t sampleDt) const;
  std::optional<FullIkReferenceSample> latestSample() const;
  vector4_t latestBaseVelocityCommand() const;
  std::string latestStatus() const;

 private:
  enum class JointSource : size_t {
    Unknown = 0,
    Arm = 1,
    Leg = 2,
  };

  struct JointLookup {
    JointSource source = JointSource::Unknown;
    full_ik_solver::Side side = full_ik_solver::Side::Left;
    size_t index = 0;
    scalar_t velocityLimit = 0.0;
  };

  void buildJointLookup();
  void bufferLoop();
  void commitLatestOutput(scalar_t sampleTime, const full_ik_solver::FullIkOutput& output, const vector4_t& baseVelocityCommand);
  vector4_t limitBaseVelocityCommand(const vector4_t& targetCommand, scalar_t sampleTime);
  bool clampJointVelocities(FullIkReferenceSample& sample) const;
  FullIkReferenceSample makeSample(scalar_t sampleTime,
                                   const full_ik_solver::FullIkOutput& output,
                                   const vector4_t& baseVelocityCommand) const;
  FullIkReferenceSample holdOrInterpolate(scalar_t sampleTime) const;
  void trimBuffer();

  static bool isFinite(const vector_t& value);
  static vector6_t basePoseVector(const Eigen::Affine3d& base);

  FullIkBufferedReferenceConfig config_;
  full_ik_solver::FullIkConfig fullIkConfig_;
  std::vector<std::string> mpcJointNames_;
  std::vector<JointLookup> jointLookup_;

  mutable std::mutex mutex_;
  FullIkPicoCommand latestCommand_;
  std::deque<FullIkReferenceSample> buffer_;
  std::string latestStatus_;
  vector4_t limitedBaseVelocityCommand_ = vector4_t::Zero();
  bool hasLimitedBaseVelocityCommand_ = false;

  std::unique_ptr<full_ik_solver::FullIkSolver> solver_;
  std::atomic_bool running_{false};
  std::thread bufferThread_;
};

}  // namespace ocs2::humanoid::ik_wb_mpc
