#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Geometry>

namespace humanoid_ik_common
{

struct IkCandidateCheckParams
{
  double max_position_error = 0.20;
  double max_orientation_error = 1.20;
  double max_position_error_increase = 0.02;
  double max_orientation_error_increase = 0.10;
  double max_joint_delta = 0.35;
};

struct IkCandidateCheckInput
{
  std::string label;
  std::vector<double> seed_joints;
  std::vector<double> candidate_joints;
  Eigen::Affine3d seed_ee_pose = Eigen::Affine3d::Identity();
  Eigen::Affine3d candidate_ee_pose = Eigen::Affine3d::Identity();
  Eigen::Affine3d target_pose = Eigen::Affine3d::Identity();
  std::optional<std::string> failure_reason;
  bool has_target = true;
};

struct IkCandidateCheckResult
{
  bool accepted = false;
  std::string reason;
  double max_joint_delta = 0.0;
  double seed_position_error = 0.0;
  double candidate_position_error = 0.0;
  double seed_orientation_error = 0.0;
  double candidate_orientation_error = 0.0;
};

class IkCandidateValidator
{
public:
  static IkCandidateCheckResult validate(
    const IkCandidateCheckParams & params,
    const IkCandidateCheckInput & input)
  {
    IkCandidateCheckResult result;

    if (input.failure_reason.has_value() && !input.failure_reason->empty()) {
      result.reason = input.label + " IK failed: " + input.failure_reason.value();
      return result;
    }
    if (!input.has_target) {
      result.accepted = true;
      result.reason = input.label + " no target";
      return result;
    }
    if (input.candidate_joints.size() != input.seed_joints.size()) {
      result.reason = input.label + " joint vector size mismatch";
      return result;
    }

    for (size_t i = 0; i < input.candidate_joints.size(); ++i) {
      if (!std::isfinite(input.candidate_joints[i])) {
        result.reason = input.label + " non-finite joint value";
        return result;
      }
      result.max_joint_delta = std::max(
        result.max_joint_delta, std::abs(input.candidate_joints[i] - input.seed_joints[i]));
    }
    if (result.max_joint_delta > params.max_joint_delta) {
      result.reason = input.label + " joint jump too large";
      return result;
    }

    result.seed_position_error =
      (input.seed_ee_pose.translation() - input.target_pose.translation()).norm();
    result.candidate_position_error =
      (input.candidate_ee_pose.translation() - input.target_pose.translation()).norm();
    result.seed_orientation_error =
      orientationDistance(input.seed_ee_pose.rotation(), input.target_pose.rotation());
    result.candidate_orientation_error =
      orientationDistance(input.candidate_ee_pose.rotation(), input.target_pose.rotation());

    if (result.candidate_position_error > params.max_position_error &&
      result.candidate_position_error > result.seed_position_error + params.max_position_error_increase)
    {
      result.reason = input.label + " position error increased";
      return result;
    }
    if (result.candidate_orientation_error > params.max_orientation_error &&
      result.candidate_orientation_error > result.seed_orientation_error + params.max_orientation_error_increase)
    {
      result.reason = input.label + " orientation error increased";
      return result;
    }

    result.accepted = true;
    result.reason = input.label + " accepted";
    return result;
  }

private:
  static double orientationDistance(const Eigen::Matrix3d & lhs, const Eigen::Matrix3d & rhs)
  {
    return std::abs(Eigen::AngleAxisd(lhs.transpose() * rhs).angle());
  }
};

}  // namespace humanoid_ik_common
