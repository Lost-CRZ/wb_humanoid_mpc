#pragma once

#include <string>
#include <vector>

#include "placo_leg_ik/placo_leg_ik_solver.hpp"

namespace placo_leg_ik
{

struct PlacoLegIkNodeParams
{
  std::string side;
  std::string base_frame;
  std::string marker_name;
  std::string marker_server_namespace;
  std::string target_source;
  std::string tf_target_frame;
  std::string tf_knee_target_frame;
  bool lock_target_z = true;
  bool lock_target_roll_pitch = true;
  double marker_scale = 0.0;
  double publish_rate = 0.0;
  double acceptance_max_position_error = 0.20;
  double acceptance_max_orientation_error = 1.20;
  double acceptance_max_position_error_increase = 0.02;
  double acceptance_max_orientation_error_increase = 0.10;
  double acceptance_max_joint_delta = 0.35;
  PlacoLegIkSolverParams solver;
};

inline std::vector<std::string> legJointNames(const std::string & side)
{
  return {
    side + "_hip_pitch_joint",
    side + "_hip_roll_joint",
    side + "_hip_yaw_joint",
    side + "_knee_joint",
    side + "_ankle_pitch_joint",
    side + "_ankle_roll_joint",
  };
}

}  // namespace placo_leg_ik
