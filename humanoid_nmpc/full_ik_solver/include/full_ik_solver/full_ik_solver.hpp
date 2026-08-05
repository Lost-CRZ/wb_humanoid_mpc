#pragma once

#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <pinocchio/fwd.hpp>
#include <Eigen/Geometry>
#include <placo/model/robot_wrapper.h>

#include "full_ik_solver/common.hpp"
#include "full_ik_solver/arm/arm_ik_group.hpp"
#include "full_ik_solver/leg/leg_posture_solver.hpp"
#include "full_ik_solver/support/support_polygon_filter.hpp"
#include "full_ik_solver/threading/full_ik_thread_manager.hpp"

namespace full_ik_solver
{

// FullIkSolver is the C++ integration layer.
//
// Input:
// - FullIkInput snapshots from the ROS node: current joint seeds, Pico posture
//   button events, and optional world-frame arm targets.
//
// Output:
// - FullIkOutput: accepted/published joint state, base target, foot targets,
//   hand target echoes, CoM, support polygon, and centralized status text.
//
// Main public API:
// - start()/stop() start and stop owned IK workers plus the thread manager.
// - setInput() replaces the latest input snapshot.
// - latestOutput() returns the last fully assembled output.
//
// Target/core function:
// - computeOnce() runs one full seed -> posture -> arm -> support -> output pass.
class FullIkSolver : public FullBodyKinematicsInterface
{
public:
  explicit FullIkSolver(const FullIkConfig & config);
  ~FullIkSolver();

  FullIkSolver(const FullIkSolver &) = delete;
  FullIkSolver & operator=(const FullIkSolver &) = delete;

  void start();
  void stop();
  void setInput(const FullIkInput & input);
  std::optional<FullIkOutput> latestOutput() const;

private:
  // Solve-pass stages. Each stage mutates only the data it owns for the current pass.
  JointState seedState(const FullIkInput & input) const;
  void updateArmStage(
    const FullIkInput & input,
    const LegTargetSet & targets,
    const JointState & seed,
    JointState & selected,
    JointState & velocities,
    SolverMonitor & monitor);
  Eigen::Vector3d applySupportStage(
    const LegTargetSet & targets,
    const JointState & seed,
    JointState & selected,
    std::vector<Eigen::Vector2d> & support_polygon,
    SolverMonitor & monitor);
  FullIkOutput makeOutput(
    const FullIkInput & input,
    const LegTargetSet & targets,
    JointState selected,
    JointState velocities,
    const Eigen::Vector3d & com,
    const std::vector<Eigen::Vector2d> & support_polygon,
    const SolverMonitor & monitor) const;

  // Full G1 model state helpers.
  void ensureInitialized(const FullIkInput & input);
  Eigen::Affine3d initialBasePose() const;
  void setRobotState(
    const Eigen::Affine3d & base,
    const JointState & positions) override;
  void setRobotJoints(const std::vector<std::string> & names, const std::vector<double> & values);
  std::optional<Eigen::Affine3d> frame(const std::string & frame_name) const override;
  Eigen::Vector3d comWorld() const override;
  FullIkOutput computeOnce(const FullIkInput & input);

  // Configuration and owned solver components.
  FullIkConfig config_;
  std::unique_ptr<FullIkThreadManager> thread_manager_;
  std::unique_ptr<ArmIkGroup> arm_group_;
  std::unique_ptr<LegPostureSolver> leg_posture_solver_;
  std::unique_ptr<SupportPolygonFilter> support_filter_;
  std::unique_ptr<placo::model::RobotWrapper> robot_;
  std::set<std::string> available_frames_;

  // Accepted state is the only state that may feed self-integration.
  bool initialized_ = false;
  bool accepted_arms_ = false;
  JointState accepted_positions_;
};

}  // namespace full_ik_solver
