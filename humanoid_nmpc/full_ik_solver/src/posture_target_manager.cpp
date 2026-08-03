#include "full_ik_solver/posture_target_manager.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace full_ik_solver
{
namespace
{

bool anyPressed(const PicoPostureButtons & buttons)
{
  return buttons.a || buttons.b || buttons.x || buttons.y;
}

bool anyRisingEdge(
  const PicoPostureButtons & current,
  const PicoPostureButtons & previous)
{
  return (current.a && !previous.a) || (current.b && !previous.b) ||
         (current.x && !previous.x) || (current.y && !previous.y);
}

}  // namespace

PostureTargetManager::PostureTargetManager(const PostureTargetConfig & config)
: config_(config)
{
}

LegTargetSet PostureTargetManager::update(
  const Eigen::Affine3d & initial_base_world,
  const Eigen::Affine3d & initial_left_foot_world,
  const Eigen::Affine3d & initial_right_foot_world,
  const PicoPostureButtons & buttons,
  double time)
{
  if (!initialized_) {
    initialize(initial_base_world, initial_left_foot_world, initial_right_foot_world);
    accepted_.status = "posture initialized";
    return accepted_;
  }

  double candidate_spacing = accepted_spacing_;
  double candidate_height = accepted_.base_world.translation().z();
  std::string no_command_status = "no posture command";
  const bool has_command = applyButtons(
    buttons, time, candidate_spacing, candidate_height, no_command_status);
  if (!has_command) {
    LegTargetSet output = accepted_;
    output.has_command = false;
    output.status = std::move(no_command_status);
    return output;
  }

  LegTargetSet output = accepted_;
  output.has_command = true;
  output.base_world.translation().z() = candidate_height;

  const double spacing_delta = candidate_spacing - accepted_spacing_;
  const double height_delta = candidate_height - accepted_.base_world.translation().z();
  output.has_spacing_command = std::abs(spacing_delta) > 1e-9;
  output.has_height_command = std::abs(height_delta) > 1e-9;
  const Eigen::Vector3d lateral = lateralAxis(output.base_world);
  output.left_foot_world.translation() += 0.5 * spacing_delta * lateral;
  output.right_foot_world.translation() -= 0.5 * spacing_delta * lateral;
  output.left_foot_world.translation().z() = accepted_.left_foot_world.translation().z();
  output.right_foot_world.translation().z() = accepted_.right_foot_world.translation().z();
  output.left_foot_world = flattenRollPitch(output.left_foot_world);
  output.right_foot_world = flattenRollPitch(output.right_foot_world);
  output.status = "posture candidate";
  return output;
}

void PostureTargetManager::accept(const LegTargetSet & targets)
{
  accepted_ = targets;
  accepted_.has_command = false;
  accepted_.status = "posture accepted";
  accepted_spacing_ = std::clamp(
    std::abs(signedSpacing(accepted_.base_world, accepted_.left_foot_world, accepted_.right_foot_world)),
    config_.min_foot_spacing, config_.max_foot_spacing);
  initialized_ = true;
}

const LegTargetSet & PostureTargetManager::acceptedTargets() const
{
  return accepted_;
}

void PostureTargetManager::initialize(
  const Eigen::Affine3d & base_world,
  const Eigen::Affine3d & left_foot_world,
  const Eigen::Affine3d & right_foot_world)
{
  accepted_.base_world = base_world;
  accepted_.left_foot_world = flattenRollPitch(left_foot_world);
  accepted_.right_foot_world = flattenRollPitch(right_foot_world);
  accepted_.left_foot_world.translation().z() = left_foot_world.translation().z();
  accepted_.right_foot_world.translation().z() = right_foot_world.translation().z();
  accepted_.has_command = false;
  accepted_.status = "posture initialized";
  accepted_spacing_ = std::clamp(
    std::abs(signedSpacing(accepted_.base_world, accepted_.left_foot_world, accepted_.right_foot_world)),
    config_.min_foot_spacing, config_.max_foot_spacing);
  initialized_ = true;
}

bool PostureTargetManager::debounced(double time) const
{
  if (last_button_time_ < 0.0) {
    return true;
  }
  return time - last_button_time_ >= config_.button_debounce_s;
}

bool PostureTargetManager::applyButtons(
  const PicoPostureButtons & buttons,
  double time,
  double & spacing,
  double & height,
  std::string & status)
{
  const bool has_pressed_button = anyPressed(buttons);
  const bool has_rising_edge = anyRisingEdge(buttons, previous_buttons_);
  previous_buttons_ = buttons;

  if (!has_pressed_button) {
    status = "no posture command";
    return false;
  }

  if (!has_rising_edge && !debounced(time)) {
    std::ostringstream stream;
    stream << "posture waiting debounce dt=" << std::fixed << std::setprecision(4)
           << (time - last_button_time_) << " limit=" << config_.button_debounce_s;
    status = stream.str();
    return false;
  }

  double spacing_delta = 0.0;
  double height_delta = 0.0;
  if (buttons.a) {
    spacing_delta += config_.foot_spacing_increment;
  }
  if (buttons.b) {
    spacing_delta -= config_.foot_spacing_increment;
  }
  if (buttons.x) {
    height_delta += config_.base_height_increment;
  }
  if (buttons.y) {
    height_delta -= config_.base_height_increment;
  }

  if (spacing_delta == 0.0 && height_delta == 0.0) {
    status = "no posture delta";
    return false;
  }

  spacing = std::clamp(spacing + spacing_delta, config_.min_foot_spacing, config_.max_foot_spacing);
  height = std::clamp(height + height_delta, config_.min_base_height, config_.max_base_height);
  last_button_time_ = time;
  return true;
}

Eigen::Vector3d PostureTargetManager::lateralAxis(const Eigen::Affine3d & base_world) const
{
  Eigen::Vector3d axis = yawOnlyRotation(base_world.rotation()) * Eigen::Vector3d::UnitY();
  if (axis.norm() < 1e-9) {
    return Eigen::Vector3d::UnitY();
  }
  return axis.normalized();
}

double PostureTargetManager::signedSpacing(
  const Eigen::Affine3d & base_world,
  const Eigen::Affine3d & left_foot_world,
  const Eigen::Affine3d & right_foot_world) const
{
  return (left_foot_world.translation() - right_foot_world.translation()).dot(lateralAxis(base_world));
}

}  // namespace full_ik_solver
