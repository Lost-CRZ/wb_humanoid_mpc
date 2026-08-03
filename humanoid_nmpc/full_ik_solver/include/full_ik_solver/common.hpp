#pragma once

#include <algorithm>
#include <cmath>
#include <fstream>
#include <optional>
#include <regex>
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

struct PicoPostureButtons
{
  bool a = false;
  bool b = false;
  bool x = false;
  bool y = false;
};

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
  Eigen::Affine3d left_foot_world = Eigen::Affine3d::Identity();
  Eigen::Affine3d right_foot_world = Eigen::Affine3d::Identity();
  bool has_command = false;
  bool has_height_command = false;
  bool has_spacing_command = false;
  std::string status = "no_command";
};

struct FullIkConfig
{
  PlacoArmIkSolverParams left_arm;
  PlacoArmIkSolverParams right_arm;
  PlacoLegIkSolverParams left_leg;
  PlacoLegIkSolverParams right_leg;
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
  std::string left_hand_target_frame = "g1_left_hand_target";
  std::string right_hand_target_frame = "g1_right_hand_target";
  std::string left_elbow_target_frame = "g1_left_elbow_target";
  std::string right_elbow_target_frame = "g1_right_elbow_target";

  std::vector<std::string> output_joint_names;
  std::vector<double> initial_left_leg_positions;
  std::vector<double> initial_right_leg_positions;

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
};

struct FullIkInput
{
  PicoPostureButtons buttons;
  std::vector<double> left_leg_seed;
  std::vector<double> right_leg_seed;
  std::vector<double> left_arm_seed;
  std::vector<double> right_arm_seed;
  std::optional<Eigen::Affine3d> left_hand_target_world;
  std::optional<Eigen::Affine3d> right_hand_target_world;
  std::optional<Eigen::Affine3d> left_elbow_target_world;
  std::optional<Eigen::Affine3d> right_elbow_target_world;
  double time = 0.0;
};

struct FullIkOutput
{
  Eigen::Affine3d base_target = Eigen::Affine3d::Identity();
  Eigen::Affine3d left_foot_target_world = Eigen::Affine3d::Identity();
  Eigen::Affine3d right_foot_target_world = Eigen::Affine3d::Identity();
  std::vector<double> left_leg_positions;
  std::vector<double> right_leg_positions;
  std::vector<double> left_arm_positions;
  std::vector<double> right_arm_positions;
  Eigen::Vector3d com_world = Eigen::Vector3d::Zero();
  std::vector<Eigen::Vector2d> support_polygon;
  std::optional<Eigen::Affine3d> left_hand_target_world;
  std::optional<Eigen::Affine3d> right_hand_target_world;
  std::string status;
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
  auto names = leftLegJointNames();
  const auto right = rightLegJointNames();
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
  auto names = lowerJointNames();
  names.insert(names.end(), {"waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"});
  const auto left_arm = leftArmJointNames();
  const auto right_arm = rightArmJointNames();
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
    const auto & a = polygon[i];
    const auto & b = polygon[(i + 1) % polygon.size()];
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
