#pragma once

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Dense>

namespace lower_posture_controller
{

struct LowerPostureControllerConfig
{
  std::string urdf_path;
  std::string base_frame = "pelvis";
  std::string left_foot_frame = "left_ankle_roll_link";
  std::string right_foot_frame = "right_ankle_roll_link";
  std::vector<std::string> joint_names;

  double solver_hz = 100.0;
  int solver_iterations = 4;
  double joint_velocity_limit = 5.0;
  bool enforce_joint_limits = false;
  bool enforce_velocity_limits = false;
  double foot_position_weight = 1.0;
  double flat_orientation_weight = 1.0;
  double regularization_weight = 1e-4;

  double base_height_increment = 0.01;
  double foot_spacing_increment = 0.01;
  double min_base_height = 0.45;
  double max_base_height = 0.9;
  double min_foot_spacing = 0.10;
  double max_foot_spacing = 0.55;
  double button_debounce_s = 0.15;

  double foot_polygon_x_min = -0.08;
  double foot_polygon_x_max = 0.14;
  double foot_polygon_y_half_width = 0.05;
  double com_margin = 0.0;
};

struct PicoPostureButtons
{
  bool a = false;
  bool b = false;
  bool x = false;
  bool y = false;
};

struct LowerPostureInput
{
  Eigen::Affine3d base_pose = Eigen::Affine3d::Identity();
  Eigen::Affine3d left_foot_pose = Eigen::Affine3d::Identity();
  Eigen::Affine3d right_foot_pose = Eigen::Affine3d::Identity();
  std::vector<double> joint_positions;
  PicoPostureButtons buttons;
  double time = 0.0;
};

enum class LowerPostureStatus
{
  Accepted,
  NoCommand,
  RejectedComOutsideSupport,
  RejectedIkFailure
};

struct LowerPostureOutput
{
  LowerPostureStatus status = LowerPostureStatus::NoCommand;
  std::string status_message;
  Eigen::Affine3d base_target = Eigen::Affine3d::Identity();
  Eigen::Affine3d left_foot_target = Eigen::Affine3d::Identity();
  Eigen::Affine3d right_foot_target = Eigen::Affine3d::Identity();
  Eigen::Vector3d com_world = Eigen::Vector3d::Zero();
  std::vector<Eigen::Vector2d> support_polygon;
  std::vector<Eigen::Vector3d> projection_points_world;
  std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> projection_segments_world;
  std::vector<double> joint_positions;
  std::vector<double> joint_velocities;
};

class LowerPostureController
{
public:
  explicit LowerPostureController(const LowerPostureControllerConfig & config);
  ~LowerPostureController();

  LowerPostureController(const LowerPostureController &) = delete;
  LowerPostureController & operator=(const LowerPostureController &) = delete;

  const std::vector<std::string> & jointNames() const;
  LowerPostureOutput compute(const LowerPostureInput & input);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

const char * toString(LowerPostureStatus status);

}  // namespace lower_posture_controller
