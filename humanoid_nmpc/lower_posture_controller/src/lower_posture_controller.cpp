#include <pinocchio/fwd.hpp>

#include "lower_posture_controller/lower_posture_controller.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <regex>
#include <set>
#include <stdexcept>

#include <Eigen/Geometry>
#include <placo/kinematics/kinematics_solver.h>
#include <placo/model/robot_wrapper.h>

namespace lower_posture_controller
{
namespace
{

using placo::kinematics::KinematicsSolver;
using placo::kinematics::OrientationTask;
using placo::kinematics::PositionTask;
using placo::model::RobotWrapper;

std::string readFile(const std::string & path)
{
  std::ifstream in(path);
  if (!in) {
    throw std::runtime_error("failed to open " + path);
  }
  return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

std::string stripGeometryBlocks(std::string urdf)
{
  urdf = std::regex_replace(urdf, std::regex(R"(<visual\b[^>]*>[\s\S]*?</visual>)"), "");
  urdf = std::regex_replace(urdf, std::regex(R"(<collision\b[^>]*>[\s\S]*?</collision>)"), "");
  return urdf;
}

Eigen::Matrix3d yawOnlyRotation(const Eigen::Matrix3d & rotation)
{
  const double yaw = std::atan2(rotation(1, 0), rotation(0, 0));
  return Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
}

Eigen::Vector3d lateralAxis(const Eigen::Affine3d & base_pose)
{
  Eigen::Vector3d axis = yawOnlyRotation(base_pose.rotation()) * Eigen::Vector3d::UnitY();
  if (axis.norm() < 1e-9) {
    return Eigen::Vector3d::UnitY();
  }
  return axis.normalized();
}

double signedSpacing(
  const Eigen::Affine3d & base_pose,
  const Eigen::Affine3d & left_foot,
  const Eigen::Affine3d & right_foot)
{
  return (left_foot.translation() - right_foot.translation()).dot(lateralAxis(base_pose));
}

bool buttonRising(bool now, bool previous)
{
  return now && !previous;
}

double cross(
  const Eigen::Vector2d & origin,
  const Eigen::Vector2d & a,
  const Eigen::Vector2d & b)
{
  return (a.x() - origin.x()) * (b.y() - origin.y()) -
         (a.y() - origin.y()) * (b.x() - origin.x());
}

std::vector<Eigen::Vector2d> convexHull(std::vector<Eigen::Vector2d> points)
{
  std::sort(points.begin(), points.end(), [](const auto & lhs, const auto & rhs) {
    if (lhs.x() == rhs.x()) {
      return lhs.y() < rhs.y();
    }
    return lhs.x() < rhs.x();
  });
  points.erase(std::unique(points.begin(), points.end(), [](const auto & lhs, const auto & rhs) {
    return (lhs - rhs).norm() < 1e-9;
  }), points.end());

  if (points.size() <= 2) {
    return points;
  }

  std::vector<Eigen::Vector2d> hull;
  for (const auto & point : points) {
    while (hull.size() >= 2 &&
      cross(hull[hull.size() - 2], hull.back(), point) <= 0.0)
    {
      hull.pop_back();
    }
    hull.push_back(point);
  }

  const auto lower_size = hull.size();
  for (auto it = points.rbegin() + 1; it != points.rend(); ++it) {
    while (hull.size() > lower_size &&
      cross(hull[hull.size() - 2], hull.back(), *it) <= 0.0)
    {
      hull.pop_back();
    }
    hull.push_back(*it);
  }
  hull.pop_back();
  return hull;
}

bool pointInsideConvexPolygon(
  const Eigen::Vector2d & point,
  const std::vector<Eigen::Vector2d> & polygon)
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

std::vector<Eigen::Vector2d> footCorners(
  const Eigen::Affine3d & foot_pose,
  const LowerPostureControllerConfig & config)
{
  const double x_min = config.foot_polygon_x_min + config.com_margin;
  const double x_max = config.foot_polygon_x_max - config.com_margin;
  const double y_half = config.foot_polygon_y_half_width - config.com_margin;
  if (x_min >= x_max || y_half <= 0.0) {
    throw std::runtime_error("support polygon dimensions are invalid after com_margin");
  }

  const Eigen::Matrix3d rotation = yawOnlyRotation(foot_pose.rotation());
  const std::array<Eigen::Vector3d, 4> local = {
    Eigen::Vector3d{x_min, -y_half, 0.0},
    Eigen::Vector3d{x_min, y_half, 0.0},
    Eigen::Vector3d{x_max, -y_half, 0.0},
    Eigen::Vector3d{x_max, y_half, 0.0},
  };

  std::vector<Eigen::Vector2d> corners;
  corners.reserve(local.size());
  for (const auto & corner : local) {
    const Eigen::Vector3d world = foot_pose.translation() + rotation * corner;
    corners.emplace_back(world.x(), world.y());
  }
  return corners;
}

std::vector<std::vector<std::string>> projectionChains()
{
  return {
    {"pelvis", "torso_link", "head_link"},
    {
      "pelvis", "left_hip_pitch_link", "left_hip_roll_link", "left_hip_yaw_link",
      "left_knee_link", "left_ankle_pitch_link", "left_ankle_roll_link",
    },
    {
      "pelvis", "right_hip_pitch_link", "right_hip_roll_link", "right_hip_yaw_link",
      "right_knee_link", "right_ankle_pitch_link", "right_ankle_roll_link",
    },
    {
      "torso_link", "left_shoulder_pitch_link", "left_shoulder_roll_link",
      "left_shoulder_yaw_link", "left_elbow_link", "left_wrist_roll_link",
      "left_wrist_pitch_link", "left_wrist_yaw_link",
    },
    {
      "torso_link", "right_shoulder_pitch_link", "right_shoulder_roll_link",
      "right_shoulder_yaw_link", "right_elbow_link", "right_wrist_roll_link",
      "right_wrist_pitch_link", "right_wrist_yaw_link",
    },
  };
}

}  // namespace

struct LowerPostureController::Impl
{
  explicit Impl(const LowerPostureControllerConfig & input_config)
  : config(input_config)
  {
    validateConfig();

    const auto clean_urdf = stripGeometryBlocks(readFile(config.urdf_path));
    robot = std::make_unique<RobotWrapper>(
      config.urdf_path, RobotWrapper::Flags::IGNORE_COLLISIONS, clean_urdf);
    robot->reset();
    robot->set_velocity_limits(config.joint_velocity_limit);
    robot->update_kinematics();
    const auto frames = robot->frame_names();
    available_frames.insert(frames.begin(), frames.end());

    solver = std::make_unique<KinematicsSolver>(*robot);
    solver->dt = 1.0 / config.solver_hz;
    solver->mask_fbase(true);
    solver->enable_joint_limits(config.enforce_joint_limits);
    solver->enable_velocity_limits(config.enforce_velocity_limits);

    const std::set<std::string> controlled(config.joint_names.begin(), config.joint_names.end());
    for (const auto & joint : robot->joint_names(false)) {
      if (controlled.find(joint) == controlled.end()) {
        solver->mask_dof(joint);
      }
    }

    left_xy_task = &solver->add_position_task(
      config.left_foot_frame, robot->get_T_world_frame(config.left_foot_frame).translation());
    right_xy_task = &solver->add_position_task(
      config.right_foot_frame, robot->get_T_world_frame(config.right_foot_frame).translation());
    left_xy_task->configure("left_foot_xy", "soft", config.foot_position_weight);
    right_xy_task->configure("right_foot_xy", "soft", config.foot_position_weight);
    left_xy_task->mask.set_axises("xy", "task");
    right_xy_task->mask.set_axises("xy", "task");

    left_z_task = &solver->add_position_task(
      config.left_foot_frame, robot->get_T_world_frame(config.left_foot_frame).translation());
    right_z_task = &solver->add_position_task(
      config.right_foot_frame, robot->get_T_world_frame(config.right_foot_frame).translation());
    left_z_task->configure("left_foot_contact_z", "hard", 1.0);
    right_z_task->configure("right_foot_contact_z", "hard", 1.0);
    left_z_task->mask.set_axises("z", "task");
    right_z_task->mask.set_axises("z", "task");

    left_flat_task = &solver->add_orientation_task(
      config.left_foot_frame, yawOnlyRotation(robot->get_T_world_frame(config.left_foot_frame).rotation()));
    right_flat_task = &solver->add_orientation_task(
      config.right_foot_frame, yawOnlyRotation(robot->get_T_world_frame(config.right_foot_frame).rotation()));
    left_flat_task->configure("left_flat_foot", "hard", config.flat_orientation_weight);
    right_flat_task->configure("right_flat_foot", "hard", config.flat_orientation_weight);
    left_flat_task->mask.set_axises("xy", "task");
    right_flat_task->mask.set_axises("xy", "task");

    solver->add_regularization_task(config.regularization_weight);
  }

  void validateConfig() const
  {
    if (config.urdf_path.empty()) {
      throw std::runtime_error("robot.urdf_path must not be empty");
    }
    if (config.base_frame.empty() || config.left_foot_frame.empty() ||
      config.right_foot_frame.empty())
    {
      throw std::runtime_error("robot base and foot frame names must not be empty");
    }
    if (config.joint_names.empty()) {
      throw std::runtime_error("robot.joint_names must not be empty");
    }
    if (config.solver_hz <= 0.0 || config.solver_iterations <= 0 ||
      config.joint_velocity_limit <= 0.0)
    {
      throw std::runtime_error("solver_hz, solver_iterations, and joint_velocity_limit must be positive");
    }
    if (config.base_height_increment < 0.0 || config.foot_spacing_increment < 0.0 ||
      config.button_debounce_s < 0.0)
    {
      throw std::runtime_error("button increments and debounce must be non-negative");
    }
    if (config.min_base_height > config.max_base_height ||
      config.min_foot_spacing > config.max_foot_spacing)
    {
      throw std::runtime_error("posture min values must not exceed max values");
    }
  }

  void setJointPositions(const std::vector<double> & positions)
  {
    if (positions.empty()) {
      return;
    }
    if (positions.size() != config.joint_names.size()) {
      throw std::runtime_error("joint position input size does not match robot.joint_names");
    }
    for (size_t i = 0; i < positions.size(); ++i) {
      robot->set_joint(config.joint_names[i], positions[i]);
    }
    robot->update_kinematics();
  }

  std::vector<double> jointPositions() const
  {
    std::vector<double> positions;
    positions.reserve(config.joint_names.size());
    for (const auto & joint : config.joint_names) {
      positions.push_back(robot->get_joint(joint));
    }
    return positions;
  }

  std::vector<double> jointVelocities() const
  {
    std::vector<double> velocities;
    velocities.reserve(config.joint_names.size());
    for (const auto & joint : config.joint_names) {
      velocities.push_back(robot->get_joint_velocity(joint));
    }
    return velocities;
  }

  void initialize(const LowerPostureInput & input)
  {
    robot->set_T_world_fbase(input.base_pose);
    setJointPositions(input.joint_positions);
    robot->update_kinematics();

    accepted_base = input.base_pose;
    accepted_left = input.left_foot_pose;
    accepted_right = input.right_foot_pose;
    if (accepted_left.matrix().isIdentity(1e-12)) {
      accepted_left = robot->get_T_world_frame(config.left_foot_frame);
    }
    if (accepted_right.matrix().isIdentity(1e-12)) {
      accepted_right = robot->get_T_world_frame(config.right_foot_frame);
    }
    accepted_left.linear() = yawOnlyRotation(accepted_left.rotation());
    accepted_right.linear() = yawOnlyRotation(accepted_right.rotation());
    accepted_spacing = std::clamp(
      std::abs(signedSpacing(accepted_base, accepted_left, accepted_right)),
      config.min_foot_spacing, config.max_foot_spacing);
    accepted_q = jointPositions();
    initialized = true;
  }

  std::vector<Eigen::Vector2d> supportPolygon(
    const Eigen::Affine3d & left,
    const Eigen::Affine3d & right) const
  {
    auto points = footCorners(left, config);
    auto right_points = footCorners(right, config);
    points.insert(points.end(), right_points.begin(), right_points.end());
    return convexHull(std::move(points));
  }

  bool debounced(double time) const
  {
    if (last_button_time < 0.0) {
      return true;
    }
    return time - last_button_time >= config.button_debounce_s;
  }

  bool applyButtons(const PicoPostureButtons & buttons, double time, double & spacing, double & base_height)
  {
    if (!debounced(time)) {
      previous_buttons = buttons;
      return false;
    }

    double spacing_delta = 0.0;
    double height_delta = 0.0;
    if (buttonRising(buttons.a, previous_buttons.a)) {
      spacing_delta += config.foot_spacing_increment;
    }
    if (buttonRising(buttons.b, previous_buttons.b)) {
      spacing_delta -= config.foot_spacing_increment;
    }
    if (buttonRising(buttons.x, previous_buttons.x)) {
      height_delta += config.base_height_increment;
    }
    if (buttonRising(buttons.y, previous_buttons.y)) {
      height_delta -= config.base_height_increment;
    }
    previous_buttons = buttons;

    if (spacing_delta == 0.0 && height_delta == 0.0) {
      return false;
    }

    spacing = std::clamp(spacing + spacing_delta, config.min_foot_spacing, config.max_foot_spacing);
    base_height = std::clamp(base_height + height_delta, config.min_base_height, config.max_base_height);
    last_button_time = time;
    return true;
  }

  LowerPostureOutput currentOutput(LowerPostureStatus status, const std::string & message)
  {
    syncAcceptedRobotState();

    LowerPostureOutput output;
    output.status = status;
    output.status_message = message;
    output.base_target = accepted_base;
    output.left_foot_target = accepted_left;
    output.right_foot_target = accepted_right;
    output.joint_positions = accepted_q;
    output.joint_velocities.assign(accepted_q.size(), 0.0);
    output.com_world = robot->com_world();
    output.support_polygon = supportPolygon(accepted_left, accepted_right);
    fillProjection(output);
    return output;
  }

  LowerPostureOutput solveCandidate(
    const Eigen::Affine3d & base,
    const Eigen::Affine3d & left,
    const Eigen::Affine3d & right,
    double spacing,
    const std::vector<double> & seed_q)
  {
    robot->set_T_world_fbase(base);
    setJointPositions(seed_q.empty() ? accepted_q : seed_q);
    robot->update_kinematics();

    left_xy_task->target_world = left.translation();
    right_xy_task->target_world = right.translation();
    left_z_task->target_world = left.translation();
    right_z_task->target_world = right.translation();
    left_flat_task->R_world_frame = yawOnlyRotation(left.rotation());
    right_flat_task->R_world_frame = yawOnlyRotation(right.rotation());

    for (int i = 0; i < config.solver_iterations; ++i) {
      solver->solve(true);
      robot->update_kinematics();
    }

    const Eigen::Vector3d com = robot->com_world();
    const auto polygon = supportPolygon(left, right);
    const Eigen::Vector2d com_xy(com.x(), com.y());
    if (!pointInsideConvexPolygon(com_xy, polygon)) {
      robot->set_T_world_fbase(accepted_base);
      setJointPositions(accepted_q);
      robot->update_kinematics();
      return currentOutput(
        LowerPostureStatus::RejectedComOutsideSupport,
        "candidate rejected: CoM is outside support polygon");
    }

    accepted_base = base;
    accepted_left = left;
    accepted_right = right;
    accepted_spacing = spacing;
    accepted_q = jointPositions();

    LowerPostureOutput output;
    output.status = LowerPostureStatus::Accepted;
    output.status_message = "accepted";
    output.base_target = accepted_base;
    output.left_foot_target = accepted_left;
    output.right_foot_target = accepted_right;
    output.com_world = com;
    output.support_polygon = polygon;
    output.joint_positions = accepted_q;
    output.joint_velocities = jointVelocities();
    fillProjection(output);
    return output;
  }

  void syncAcceptedRobotState()
  {
    if (accepted_q.empty()) {
      return;
    }
    robot->set_T_world_fbase(accepted_base);
    setJointPositions(accepted_q);
    robot->update_kinematics();
  }

  bool hasFrame(const std::string & frame) const
  {
    return available_frames.find(frame) != available_frames.end();
  }

  Eigen::Vector3d framePosition(const std::string & frame)
  {
    return robot->get_T_world_frame(frame).translation();
  }

  void fillProjection(LowerPostureOutput & output)
  {
    std::set<std::string> unique_frames;
    for (const auto & chain : projectionChains()) {
      for (const auto & frame : chain) {
        if (hasFrame(frame)) {
          unique_frames.insert(frame);
        }
      }
    }

    output.projection_points_world.clear();
    output.projection_points_world.reserve(unique_frames.size());
    for (const auto & frame : unique_frames) {
      output.projection_points_world.push_back(framePosition(frame));
    }

    output.projection_segments_world.clear();
    for (const auto & chain : projectionChains()) {
      for (size_t i = 1; i < chain.size(); ++i) {
        if (!hasFrame(chain[i - 1]) || !hasFrame(chain[i])) {
          continue;
        }
        output.projection_segments_world.emplace_back(
          framePosition(chain[i - 1]), framePosition(chain[i]));
      }
    }
  }

  LowerPostureControllerConfig config;
  std::unique_ptr<RobotWrapper> robot;
  std::unique_ptr<KinematicsSolver> solver;
  std::set<std::string> available_frames;
  PositionTask * left_xy_task = nullptr;
  PositionTask * right_xy_task = nullptr;
  PositionTask * left_z_task = nullptr;
  PositionTask * right_z_task = nullptr;
  OrientationTask * left_flat_task = nullptr;
  OrientationTask * right_flat_task = nullptr;

  bool initialized = false;
  PicoPostureButtons previous_buttons;
  double last_button_time = -1.0;
  double accepted_spacing = 0.0;
  Eigen::Affine3d accepted_base = Eigen::Affine3d::Identity();
  Eigen::Affine3d accepted_left = Eigen::Affine3d::Identity();
  Eigen::Affine3d accepted_right = Eigen::Affine3d::Identity();
  std::vector<double> accepted_q;
};

LowerPostureController::LowerPostureController(const LowerPostureControllerConfig & config)
: impl_(std::make_unique<Impl>(config))
{
}

LowerPostureController::~LowerPostureController() = default;

const std::vector<std::string> & LowerPostureController::jointNames() const
{
  return impl_->config.joint_names;
}

LowerPostureOutput LowerPostureController::compute(const LowerPostureInput & input)
{
  try {
    if (!impl_->initialized) {
      impl_->initialize(input);
      return impl_->currentOutput(LowerPostureStatus::Accepted, "initialized");
    }

    double candidate_spacing = impl_->accepted_spacing;
    double candidate_height = impl_->accepted_base.translation().z();
    const bool has_command = impl_->applyButtons(input.buttons, input.time, candidate_spacing, candidate_height);
    if (!has_command) {
      return impl_->currentOutput(LowerPostureStatus::NoCommand, "no button edge");
    }

    Eigen::Affine3d base = impl_->accepted_base;
    base.translation().z() = candidate_height;

    const double spacing_delta = candidate_spacing - impl_->accepted_spacing;
    const Eigen::Vector3d lateral = lateralAxis(base);
    Eigen::Affine3d left = impl_->accepted_left;
    Eigen::Affine3d right = impl_->accepted_right;
    left.translation() += 0.5 * spacing_delta * lateral;
    right.translation() -= 0.5 * spacing_delta * lateral;
    left.linear() = yawOnlyRotation(left.rotation());
    right.linear() = yawOnlyRotation(right.rotation());

    return impl_->solveCandidate(base, left, right, candidate_spacing, input.joint_positions);
  } catch (const std::exception & e) {
    auto output = impl_->currentOutput(LowerPostureStatus::RejectedIkFailure, e.what());
    output.status_message = std::string("candidate rejected: ") + e.what();
    return output;
  }
}

const char * toString(LowerPostureStatus status)
{
  switch (status) {
    case LowerPostureStatus::Accepted:
      return "accepted";
    case LowerPostureStatus::NoCommand:
      return "no_command";
    case LowerPostureStatus::RejectedComOutsideSupport:
      return "rejected_com_outside_support";
    case LowerPostureStatus::RejectedIkFailure:
      return "rejected_ik_failure";
  }
  return "unknown";
}

}  // namespace lower_posture_controller
