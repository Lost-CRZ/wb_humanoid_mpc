#pragma once

#include <string>
#include <vector>

#include "placo_arm_ik/placo_arm_ik_solver.hpp"

namespace placo_arm_ik
{

struct PlacoArmIkNodeParams
{
  std::string side;
  std::string base_frame;
  std::string marker_name;
  std::string marker_server_namespace;
  std::string target_source;
  std::string tf_target_frame;
  std::string tf_elbow_target_frame;
  double marker_scale = 0.0;
  double publish_rate = 0.0;
  double acceptance_max_position_error = 0.20;
  double acceptance_max_orientation_error = 1.20;
  double acceptance_max_position_error_increase = 0.02;
  double acceptance_max_orientation_error_increase = 0.10;
  double acceptance_max_joint_delta = 0.35;
  PlacoArmIkSolverParams solver;
};

inline std::vector<std::string> armJointNames(const std::string & side)
{
  return {
    side + "_shoulder_pitch_joint",
    side + "_shoulder_roll_joint",
    side + "_shoulder_yaw_joint",
    side + "_elbow_joint",
    side + "_wrist_roll_joint",
    side + "_wrist_pitch_joint",
    side + "_wrist_yaw_joint",
  };
}

}  // namespace placo_arm_ik
