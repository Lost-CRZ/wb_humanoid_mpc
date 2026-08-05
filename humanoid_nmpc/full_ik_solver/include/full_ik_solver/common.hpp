#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <optional>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <humanoid_ik_common/ik_candidate_validator.hpp>
#include <placo_arm_ik/placo_arm_ik_solver.hpp>
#include <placo_leg_ik/placo_leg_ik_solver.hpp>

namespace full_ik_solver
{

using humanoid_ik_common::IkCandidateCheckParams;
using placo_arm_ik::PlacoArmIkSolverParams;
using placo_leg_ik::PlacoLegIkSolverParams;

enum class Side : size_t
{
  Left = 0,
  Right = 1,
};

enum class Limb : size_t
{
  Arm = 0,
  Leg = 1,
};

template<typename T>
using SideArray = std::array<T, 2>;

template<typename T>
using LimbArray = std::array<T, 2>;

using FootPoseSet = SideArray<Eigen::Affine3d>;
using OptionalPoseSet = SideArray<std::optional<Eigen::Affine3d>>;
using TargetFrameSet = SideArray<std::string>;

inline constexpr SideArray<Side> allSides()
{
  return {Side::Left, Side::Right};
}

inline constexpr size_t sideIndex(Side side)
{
  return static_cast<size_t>(side);
}

inline constexpr size_t limbIndex(Limb limb)
{
  return static_cast<size_t>(limb);
}

inline constexpr Side opposite(Side side)
{
  return side == Side::Left ? Side::Right : Side::Left;
}

inline std::string sideName(Side side)
{
  return side == Side::Left ? "left" : "right";
}

template<typename T>
inline T & bySide(SideArray<T> & values, Side side)
{
  return values[sideIndex(side)];
}

template<typename T>
inline const T & bySide(const SideArray<T> & values, Side side)
{
  return values[sideIndex(side)];
}

template<typename T>
inline T & byLimb(LimbArray<T> & values, Limb limb)
{
  return values[limbIndex(limb)];
}

template<typename T>
inline const T & byLimb(const LimbArray<T> & values, Limb limb)
{
  return values[limbIndex(limb)];
}

template<typename T>
inline T & bySideLimb(SideArray<LimbArray<T>> & values, Side side, Limb limb)
{
  return byLimb(bySide(values, side), limb);
}

template<typename T>
inline const T & bySideLimb(const SideArray<LimbArray<T>> & values, Side side, Limb limb)
{
  return byLimb(bySide(values, side), limb);
}

// JointState keeps mirrored arm/leg, left/right joint vectors behind named
// accessors. Call sites should use arm(side) or leg(side) so the data layer
// reads as robot structure instead of raw side/limb indexing.
struct JointState
{
  SideArray<LimbArray<std::vector<double>>> values;

  std::vector<double> & arm(Side side)
  {
    return bySideLimb(values, side, Limb::Arm);
  }

  const std::vector<double> & arm(Side side) const
  {
    return bySideLimb(values, side, Limb::Arm);
  }

  std::vector<double> & leg(Side side)
  {
    return bySideLimb(values, side, Limb::Leg);
  }

  const std::vector<double> & leg(Side side) const
  {
    return bySideLimb(values, side, Limb::Leg);
  }
};

struct PicoPostureButtons
{
  bool a = false;
  bool b = false;
  bool x = false;
  bool y = false;
};

inline std::string buttonStatus(const PicoPostureButtons & buttons)
{
  std::ostringstream stream;
  stream << "buttons=A" << (buttons.a ? 1 : 0)
         << " B" << (buttons.b ? 1 : 0)
         << " X" << (buttons.x ? 1 : 0)
         << " Y" << (buttons.y ? 1 : 0);
  return stream.str();
}

inline bool hasPostureCommand(const PicoPostureButtons & buttons)
{
  return buttons.a || buttons.b || buttons.x || buttons.y;
}

inline std::string postureCommandText(const PicoPostureButtons & buttons)
{
  std::vector<std::string> terms;
  if (buttons.a) {
    terms.push_back("lateral increase");
  }
  if (buttons.b) {
    terms.push_back("lateral decrease");
  }
  if (buttons.x) {
    terms.push_back("height increase");
  }
  if (buttons.y) {
    terms.push_back("height decrease");
  }

  if (terms.empty()) {
    return "none";
  }

  std::ostringstream stream;
  for (size_t i = 0; i < terms.size(); ++i) {
    if (i > 0) {
      stream << ", ";
    }
    stream << terms[i];
  }
  return stream.str();
}

struct PostureTargetConfig
{
  double base_height_increment = 0.01;
  double foot_spacing_increment = 0.01;
  double min_base_height = 0.45;
  double max_base_height = 0.9;
  double min_foot_spacing = 0.10;
  double max_foot_spacing = 0.55;
  double button_debounce_s = 0.15;
  double stance_xy_tolerance = 0.003;
  double stance_z_tolerance = 0.002;
};

struct SupportPolygonConfig
{
  double foot_x_min = -0.08;
  double foot_x_max = 0.14;
  double foot_y_half_width = 0.05;
  double com_margin = 0.0;
  int filter_iterations = 12;
};

struct LegTargetSet
{
  Eigen::Affine3d base_world = Eigen::Affine3d::Identity();
  FootPoseSet foot_world = {
    Eigen::Affine3d::Identity(),
    Eigen::Affine3d::Identity(),
  };
  bool has_command = false;
  bool has_height_command = false;
  bool has_spacing_command = false;
  std::string status = "no_command";

  Eigen::Affine3d & foot(Side side)
  {
    return bySide(foot_world, side);
  }

  const Eigen::Affine3d & foot(Side side) const
  {
    return bySide(foot_world, side);
  }
};

struct FullIkConfig
{
  SideArray<PlacoArmIkSolverParams> arm;
  SideArray<PlacoLegIkSolverParams> leg;
  PostureTargetConfig posture;
  SupportPolygonConfig support;
  IkCandidateCheckParams arm_candidate_check;
  IkCandidateCheckParams leg_candidate_check;

  std::string full_urdf_path;
  std::string base_frame = "pelvis";
  std::string torso_frame = "torso_link";
  std::string joy_topic = "/pico/buttons";
  std::string joint_state_topic = "/joint_states";
  std::string output_joint_state_topic = "/joint_states";
  std::string world_frame = "world";
  bool use_anchor_relative_targets = true;
  std::string target_anchor_frame = "mid360_link";
  TargetFrameSet hand_target_frame = {
    "g1_left_hand_target",
    "g1_right_hand_target",
  };
  TargetFrameSet elbow_target_frame = {
    "g1_left_elbow_target",
    "g1_right_elbow_target",
  };

  std::vector<std::string> output_joint_names;
  SideArray<std::vector<double>> initial_leg_positions;

  bool self_integrate_when_no_joint_state = true;
  bool publish_base_tf = true;
  bool publish_com_projection = true;
  bool scale_arm_update_when_outside = true;
  bool hold_arm_update_when_outside = true;
  double publish_rate_hz = 50.0;
  double solver_thread_hz = 100.0;
  double initial_base_height = 0.72;
  double joint_state_timeout_s = 0.5;
  double target_timeout_s = 0.4;
  double projection_z = 0.0;
  int leg_steps_per_tick = 4;

  PlacoArmIkSolverParams & armParams(Side side)
  {
    return bySide(arm, side);
  }

  const PlacoArmIkSolverParams & armParams(Side side) const
  {
    return bySide(arm, side);
  }

  PlacoLegIkSolverParams & legParams(Side side)
  {
    return bySide(leg, side);
  }

  const PlacoLegIkSolverParams & legParams(Side side) const
  {
    return bySide(leg, side);
  }

  std::string & handTargetFrame(Side side)
  {
    return bySide(hand_target_frame, side);
  }

  const std::string & handTargetFrame(Side side) const
  {
    return bySide(hand_target_frame, side);
  }

  std::string & elbowTargetFrame(Side side)
  {
    return bySide(elbow_target_frame, side);
  }

  const std::string & elbowTargetFrame(Side side) const
  {
    return bySide(elbow_target_frame, side);
  }

  std::vector<double> & initialLegPositions(Side side)
  {
    return bySide(initial_leg_positions, side);
  }

  const std::vector<double> & initialLegPositions(Side side) const
  {
    return bySide(initial_leg_positions, side);
  }
};

struct FullIkInput
{
  PicoPostureButtons buttons;
  JointState seed;
  OptionalPoseSet hand_target_world;
  OptionalPoseSet elbow_target_world;
  bool targets_are_anchor_relative = false;
  double time = 0.0;

  const std::vector<double> & armSeed(Side side) const
  {
    return seed.arm(side);
  }

  const std::vector<double> & legSeed(Side side) const
  {
    return seed.leg(side);
  }

  std::optional<Eigen::Affine3d> & handTarget(Side side)
  {
    return bySide(hand_target_world, side);
  }

  const std::optional<Eigen::Affine3d> & handTarget(Side side) const
  {
    return bySide(hand_target_world, side);
  }

  std::optional<Eigen::Affine3d> & elbowTarget(Side side)
  {
    return bySide(elbow_target_world, side);
  }

  const std::optional<Eigen::Affine3d> & elbowTarget(Side side) const
  {
    return bySide(elbow_target_world, side);
  }
};

struct FullIkOutput
{
  Eigen::Affine3d base_target = Eigen::Affine3d::Identity();
  FootPoseSet foot_target_world = {
    Eigen::Affine3d::Identity(),
    Eigen::Affine3d::Identity(),
  };
  JointState positions;
  JointState velocities;
  Eigen::Vector3d com_world = Eigen::Vector3d::Zero();
  std::vector<Eigen::Vector2d> support_polygon;
  OptionalPoseSet hand_target_world;
  std::string status;

  std::vector<double> & armPositions(Side side)
  {
    return positions.arm(side);
  }

  const std::vector<double> & armPositions(Side side) const
  {
    return positions.arm(side);
  }

  std::vector<double> & legPositions(Side side)
  {
    return positions.leg(side);
  }

  const std::vector<double> & legPositions(Side side) const
  {
    return positions.leg(side);
  }

  std::vector<double> & armVelocities(Side side)
  {
    return velocities.arm(side);
  }

  const std::vector<double> & armVelocities(Side side) const
  {
    return velocities.arm(side);
  }

  std::vector<double> & legVelocities(Side side)
  {
    return velocities.leg(side);
  }

  const std::vector<double> & legVelocities(Side side) const
  {
    return velocities.leg(side);
  }

  Eigen::Affine3d & footTarget(Side side)
  {
    return bySide(foot_target_world, side);
  }

  const Eigen::Affine3d & footTarget(Side side) const
  {
    return bySide(foot_target_world, side);
  }

  std::optional<Eigen::Affine3d> & handTarget(Side side)
  {
    return bySide(hand_target_world, side);
  }

  const std::optional<Eigen::Affine3d> & handTarget(Side side) const
  {
    return bySide(hand_target_world, side);
  }
};

// SolverMonitor is the status buffer for one solve pass.
//
// Input:
// - Pico button snapshot and posture target status at pass start.
//
// Output:
// - One aggregated status string consumed by FullIkOutput.
//
// Main public API:
// - append() adds subsystem messages.
// - text() returns the final monitor line.
//
// Target/core function:
// - Keep normal monitoring centralized instead of scattering logs through
//   leg, arm, support, and node layers.
class SolverMonitor
{
public:
  explicit SolverMonitor(const PicoPostureButtons & buttons, const std::string & posture_status)
  : status_("command=" + postureCommandText(buttons) + "; posture=" + posture_status)
  {
  }

  void append(const std::string & message)
  {
    status_ += "; " + message;
  }

  const std::string & text() const
  {
    return status_;
  }

private:
  std::string status_;
};

// FullBodyKinematicsInterface is the model boundary used by solver subsystems.
//
// Input:
// - A floating-base pose and referenced JointState buffers.
//
// Output:
// - Updated model kinematics, frame poses, and CoM.
//
// Main public API:
// - setRobotState() writes one referenced state into the full model.
// - frame() reads a world-frame transform.
// - comWorld() reads full-body CoM after setRobotState().
//
// Target/core function:
// - Let leg/support classes use the full G1 model without owning or copying it.
class FullBodyKinematicsInterface
{
public:
  virtual ~FullBodyKinematicsInterface() = default;

  virtual void setRobotState(
    const Eigen::Affine3d & base,
    const JointState & positions) = 0;
  virtual std::optional<Eigen::Affine3d> frame(const std::string & frame_name) const = 0;
  virtual Eigen::Vector3d comWorld() const = 0;
};

inline std::vector<std::string> leftLegJointNames()
{
  return {
    "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
    "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
  };
}

inline std::vector<std::string> rightLegJointNames()
{
  return {
    "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
    "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
  };
}

inline std::vector<std::string> lowerJointNames()
{
  std::vector<std::string> names = leftLegJointNames();
  const std::vector<std::string> right = rightLegJointNames();
  names.insert(names.end(), right.begin(), right.end());
  return names;
}

inline std::vector<std::string> leftArmJointNames()
{
  return {
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
    "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint",
    "left_wrist_yaw_joint",
  };
}

inline std::vector<std::string> rightArmJointNames()
{
  return {
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
    "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint",
    "right_wrist_yaw_joint",
  };
}

inline std::vector<std::string> g1ActuatedJointNames()
{
  std::vector<std::string> names = lowerJointNames();
  names.insert(names.end(), {"waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"});
  const std::vector<std::string> left_arm = leftArmJointNames();
  const std::vector<std::string> right_arm = rightArmJointNames();
  names.insert(names.end(), left_arm.begin(), left_arm.end());
  names.insert(names.end(), right_arm.begin(), right_arm.end());
  return names;
}

inline std::string readFile(const std::string & path)
{
  std::ifstream in(path);
  if (!in) {
    throw std::runtime_error("failed to open " + path);
  }
  return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

inline std::string stripGeometryBlocks(std::string urdf)
{
  urdf = std::regex_replace(urdf, std::regex(R"(<visual\b[^>]*>[\s\S]*?</visual>)"), "");
  urdf = std::regex_replace(urdf, std::regex(R"(<collision\b[^>]*>[\s\S]*?</collision>)"), "");
  return urdf;
}

inline double cross(const Eigen::Vector2d & origin, const Eigen::Vector2d & a, const Eigen::Vector2d & b)
{
  return (a.x() - origin.x()) * (b.y() - origin.y()) -
         (a.y() - origin.y()) * (b.x() - origin.x());
}

inline bool pointInsideConvexPolygon(const Eigen::Vector2d & point, const std::vector<Eigen::Vector2d> & polygon)
{
  if (polygon.size() < 3) {
    return false;
  }
  double sign = 0.0;
  for (size_t i = 0; i < polygon.size(); ++i) {
    const Eigen::Vector2d & a = polygon[i];
    const Eigen::Vector2d & b = polygon[(i + 1) % polygon.size()];
    const double edge_cross = cross(a, b, point);
    if (std::abs(edge_cross) < 1e-9) {
      continue;
    }
    if (sign == 0.0) {
      sign = edge_cross;
    } else if (sign * edge_cross < 0.0) {
      return false;
    }
  }
  return true;
}

inline std::vector<double> interpolateJoints(
  const std::vector<double> & from,
  const std::vector<double> & to,
  double alpha)
{
  std::vector<double> out = from;
  for (size_t i = 0; i < out.size() && i < to.size(); ++i) {
    out[i] = from[i] + alpha * (to[i] - from[i]);
  }
  return out;
}

inline Eigen::Matrix3d yawOnlyRotation(const Eigen::Matrix3d & rotation)
{
  const double yaw = std::atan2(rotation(1, 0), rotation(0, 0));
  return Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
}

inline Eigen::Affine3d flattenRollPitch(Eigen::Affine3d pose)
{
  pose.linear() = yawOnlyRotation(pose.rotation());
  return pose;
}

}  // namespace full_ik_solver
