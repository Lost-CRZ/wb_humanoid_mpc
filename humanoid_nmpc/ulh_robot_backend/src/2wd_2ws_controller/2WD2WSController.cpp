#include "2wd_2ws_controller/2WD2WSController.h"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include <Eigen/Dense>

namespace ulh_robot_backend
{

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;
constexpr double kHertzianTorsionFactor = 3.0 * kPi / 16.0;
constexpr double kQpRegularization = 1.0e-9;
constexpr double kActiveBoundTolerance = 1.0e-9;

double readRequiredDouble(const YAML::Node & node, const std::string & key)
{
  if (!node || !node[key]) {
    throw std::runtime_error("Missing required 2WD-2WS config key: " + key);
  }
  return node[key].as<double>();
}

double readOptionalDouble(
  const YAML::Node & node,
  const std::string & key,
  const double fallback)
{
  return node && node[key] ? node[key].as<double>() : fallback;
}

bool readOptionalBool(
  const YAML::Node & node,
  const std::string & key,
  const bool fallback)
{
  return node && node[key] ? node[key].as<bool>() : fallback;
}

double positiveWeight(const double weight)
{
  return std::isfinite(weight) && weight > kQpRegularization ? weight : kQpRegularization;
}

double positiveTolerance(const double tolerance)
{
  return std::isfinite(tolerance) && tolerance >= 0.0 ? tolerance : 0.0;
}

Eigen::Matrix3d wheelConstraintMatrix(const double wheel_x)
{
  Eigen::Matrix3d matrix = Eigen::Matrix3d::Zero();
  matrix(0, 0) = 1.0;
  matrix(1, 1) = 1.0;
  matrix(1, 2) = wheel_x;
  matrix(2, 1) = wheel_x;
  matrix(2, 2) = wheel_x * wheel_x;
  return matrix;
}

double quadraticCost(
  const Eigen::Matrix2d & hessian,
  const Eigen::Vector2d & gradient,
  const Eigen::Vector2d & candidate)
{
  return 0.5 * candidate.dot(hessian * candidate) + gradient.dot(candidate);
}

bool finiteAndOrderedBounds(
  const Eigen::Vector2d & lower_bound,
  const Eigen::Vector2d & upper_bound)
{
  return lower_bound.allFinite() && upper_bound.allFinite() &&
    lower_bound.x() <= upper_bound.x() && lower_bound.y() <= upper_bound.y();
}

}  // namespace

TwoWDTwoWSControllerCore::TwoWDTwoWSControllerCore(const TwoWDTwoWSControllerConfig & config)
: qp_config_(config.qp),
  steering_pd_(config.pd.steering.kp, config.pd.steering.kd, config.pd.steering.effort_limit),
  drive_pd_(config.pd.drive.kp, config.pd.drive.kd, config.pd.drive.effort_limit)
{
}

void TwoWDTwoWSControllerCore::reset()
{
  previous_steering_ = {0.0, 0.0};
  previous_drive_direction_ = {1.0, 1.0};
  tracked_drive_velocity_ = {0.0, 0.0};
}

TwoWDTwoWSControllerOutput TwoWDTwoWSControllerCore::compute(
  const TwoWDTwoWSControllerInput & input)
{
  if (!std::isfinite(input.dt) || input.dt <= 0.0) {
    throw std::invalid_argument("2WD-2WS controller dt must be positive and finite");
  }

  TwoWDTwoWSControllerOutput output;
  output.limited_local_velocity = limitLocalVelocity(input.desired_local_velocity);
  output.wheel_target = {
    solveWheel(
      output.limited_local_velocity.x,
      output.limited_local_velocity.y +
      output.limited_local_velocity.yaw * qp_config_.front_wheel_x,
      input.have_module_state ? input.module_state[0].steering_position : previous_steering_[0],
      previous_drive_direction_[0],
      qp_config_.minimum_steering_speed,
      qp_config_.steering_reverse_hysteresis_rad),
    solveWheel(
      output.limited_local_velocity.x,
      output.limited_local_velocity.y +
      output.limited_local_velocity.yaw * qp_config_.rear_wheel_x,
      input.have_module_state ? input.module_state[1].steering_position : previous_steering_[1],
      previous_drive_direction_[1],
      qp_config_.minimum_steering_speed,
      qp_config_.steering_reverse_hysteresis_rad)};
  previous_steering_ = {output.wheel_target[0].steering, output.wheel_target[1].steering};
  for (std::size_t i = 0; i < previous_drive_direction_.size(); ++i) {
    if (std::abs(output.wheel_target[i].linear_speed) >= qp_config_.minimum_steering_speed) {
      previous_drive_direction_[i] = signedDirection(output.wheel_target[i].linear_speed);
    }
  }

  const auto alignment_gate =
    steeringAlignmentGate(input.module_state, input.have_module_state, output.wheel_target);
  const std::array<double, 2> raw_drive_target{
    std::clamp(
      alignment_gate[0] *
        (output.wheel_target[0].linear_speed +
        input.dt * wheelAccelerationAlongHeading(
          input.desired_local_acceleration, qp_config_.front_wheel_x,
          output.wheel_target[0].steering)) /
        qp_config_.wheel_radius,
      -qp_config_.max_drive_velocity, qp_config_.max_drive_velocity),
    std::clamp(
      alignment_gate[1] *
        (output.wheel_target[1].linear_speed +
        input.dt * wheelAccelerationAlongHeading(
          input.desired_local_acceleration, qp_config_.rear_wheel_x,
          output.wheel_target[1].steering)) /
        qp_config_.wheel_radius,
      -qp_config_.max_drive_velocity, qp_config_.max_drive_velocity)};

  const double max_delta = qp_config_.max_drive_acceleration * input.dt;
  for (std::size_t i = 0; i < tracked_drive_velocity_.size(); ++i) {
    tracked_drive_velocity_[i] = approach(tracked_drive_velocity_[i], raw_drive_target[i], max_delta);
    output.drive_velocity_target[i] = tracked_drive_velocity_[i];
  }

  if (input.have_module_state) {
    output.module_torque[0] = solveModuleQP(
      input.module_state[0], output.wheel_target[0].steering,
      output.drive_velocity_target[0],
      0.5 * wheelForceAlongHeading(input.desired_local_planar_force, output.wheel_target[0].steering),
      input.normal_force_per_wheel, input.dt);
    output.module_torque[1] = solveModuleQP(
      input.module_state[1], output.wheel_target[1].steering,
      output.drive_velocity_target[1],
      0.5 * wheelForceAlongHeading(input.desired_local_planar_force, output.wheel_target[1].steering),
      input.normal_force_per_wheel, input.dt);
  }

  return output;
}

double TwoWDTwoWSControllerCore::unwrapNear(const double angle, const double reference)
{
  return reference + std::remainder(angle - reference, kTwoPi);
}

double TwoWDTwoWSControllerCore::approach(
  const double current,
  const double target,
  const double maximum_delta)
{
  return current + std::clamp(target - current, -maximum_delta, maximum_delta);
}

double TwoWDTwoWSControllerCore::signedDirection(const double value)
{
  if (value > 0.0) {
    return 1.0;
  }
  if (value < 0.0) {
    return -1.0;
  }
  return 0.0;
}

double TwoWDTwoWSControllerCore::wheelSpeedSquared(
  const PlanarVelocity & command,
  const double wheel_x)
{
  const double lateral_velocity = command.y + command.yaw * wheel_x;
  return command.x * command.x + lateral_velocity * lateral_velocity;
}

double TwoWDTwoWSControllerCore::wheelAccelerationAlongHeading(
  const PlanarAcceleration & command,
  const double wheel_x,
  const double steering)
{
  const double lateral_acceleration = command.y + command.yaw * wheel_x;
  return command.x * std::cos(steering) + lateral_acceleration * std::sin(steering);
}

double TwoWDTwoWSControllerCore::wheelForceAlongHeading(
  const PlanarForce & command,
  const double steering)
{
  return command.x * std::cos(steering) + command.y * std::sin(steering);
}

double TwoWDTwoWSControllerCore::weightedVelocityError(
  const PlanarVelocity & velocity,
  const PlanarVelocity & reference,
  const QPSolverConfig & config)
{
  const double vx_error = velocity.x - reference.x;
  const double vy_error = velocity.y - reference.y;
  const double wz_error = velocity.yaw - reference.yaw;
  return positiveWeight(config.planar_vx_weight) * vx_error * vx_error +
    positiveWeight(config.planar_vy_weight) * vy_error * vy_error +
    positiveWeight(config.planar_wz_weight) * wz_error * wz_error;
}

std::pair<double, double> TwoWDTwoWSControllerCore::velocityLimitedTorqueBounds(
  const double torque_limit,
  const double velocity_constant,
  const double velocity_per_torque,
  const double velocity_limit)
{
  const double velocity_lower = (-velocity_limit - velocity_constant) / velocity_per_torque;
  const double velocity_upper = (velocity_limit - velocity_constant) / velocity_per_torque;
  double lower = std::max(-torque_limit, velocity_lower);
  double upper = std::min(torque_limit, velocity_upper);
  if (lower <= upper) {
    return {lower, upper};
  }

  if (velocity_constant > velocity_limit) {
    lower = upper = -torque_limit;
  } else if (velocity_constant < -velocity_limit) {
    lower = upper = torque_limit;
  } else {
    lower = upper = std::clamp(
      0.5 * (velocity_lower + velocity_upper), -torque_limit, torque_limit);
  }
  return {lower, upper};
}

TwoWDTwoWSWheelTarget TwoWDTwoWSControllerCore::solveWheel(
  const double velocity_x,
  const double velocity_y,
  const double steering_reference,
  const double previous_drive_direction,
  const double minimum_speed,
  const double reverse_hysteresis)
{
  const double speed = std::hypot(velocity_x, velocity_y);
  if (speed <= minimum_speed) {
    return {steering_reference, 0.0};
  }

  const double heading = std::atan2(velocity_y, velocity_x);
  const double forward_angle = unwrapNear(heading, steering_reference);
  const double reverse_angle = unwrapNear(heading + kPi, steering_reference);
  const double forward_distance = std::abs(forward_angle - steering_reference);
  const double reverse_distance = std::abs(reverse_angle - steering_reference);
  const double hysteresis = std::max(0.0, reverse_hysteresis);
  const bool previous_reverse = previous_drive_direction < 0.0;

  if (previous_reverse) {
    if (forward_distance + hysteresis < reverse_distance) {
      return {forward_angle, speed};
    }
    return {reverse_angle, -speed};
  }

  if (reverse_distance + hysteresis < forward_distance) {
    return {reverse_angle, -speed};
  }
  return {forward_angle, speed};
}

PlanarVelocity TwoWDTwoWSControllerCore::limitLocalVelocity(
  const PlanarVelocity & command) const
{
  if (qp_config_.enable_planar_velocity_projection) {
    return projectLocalVelocityWeighted(command);
  }
  return uniformLimitLocalVelocity(command);
}

PlanarVelocity TwoWDTwoWSControllerCore::uniformLimitLocalVelocity(
  const PlanarVelocity & command) const
{
  PlanarVelocity output = command;
  const double front_speed =
    std::hypot(output.x, output.y + output.yaw * qp_config_.front_wheel_x);
  const double rear_speed =
    std::hypot(output.x, output.y + output.yaw * qp_config_.rear_wheel_x);
  const double requested_speed = std::max(front_speed, rear_speed);
  const double max_linear_speed = qp_config_.max_drive_velocity * qp_config_.wheel_radius;
  if (requested_speed > max_linear_speed) {
    const double scale = max_linear_speed / requested_speed;
    output.x *= scale;
    output.y *= scale;
    output.yaw *= scale;
  }
  return output;
}

PlanarVelocity TwoWDTwoWSControllerCore::projectLocalVelocityWeighted(
  const PlanarVelocity & command) const
{
  if (isLocalVelocityFeasible(command, qp_config_.planar_projection_tolerance)) {
    return command;
  }

  const PlanarVelocity fallback = uniformLimitLocalVelocity(command);
  PlanarVelocity best = fallback;
  double best_cost = weightedVelocityError(best, command, qp_config_);

  PlanarVelocity candidate;
  if (solveSingleActiveProjection(command, true, candidate) &&
    weightedVelocityError(candidate, command, qp_config_) < best_cost)
  {
    best = candidate;
    best_cost = weightedVelocityError(best, command, qp_config_);
  }

  if (solveSingleActiveProjection(command, false, candidate) &&
    weightedVelocityError(candidate, command, qp_config_) < best_cost)
  {
    best = candidate;
    best_cost = weightedVelocityError(best, command, qp_config_);
  }

  if (solveBothActiveProjection(command, candidate) &&
    weightedVelocityError(candidate, command, qp_config_) < best_cost)
  {
    best = candidate;
  }

  return best;
}

bool TwoWDTwoWSControllerCore::isLocalVelocityFeasible(
  const PlanarVelocity & command,
  const double tolerance) const
{
  const double max_linear_speed = qp_config_.max_drive_velocity * qp_config_.wheel_radius;
  const double max_speed_squared = max_linear_speed * max_linear_speed;
  const double allowed_error = positiveTolerance(tolerance);
  return wheelSpeedSquared(command, qp_config_.front_wheel_x) <= max_speed_squared + allowed_error &&
    wheelSpeedSquared(command, qp_config_.rear_wheel_x) <= max_speed_squared + allowed_error;
}

bool TwoWDTwoWSControllerCore::projectVelocityWithMultipliers(
  const PlanarVelocity & command,
  const double front_multiplier,
  const double rear_multiplier,
  PlanarVelocity & result) const
{
  if (front_multiplier < 0.0 || rear_multiplier < 0.0) {
    return false;
  }

  Eigen::Matrix3d weights = Eigen::Matrix3d::Zero();
  weights(0, 0) = positiveWeight(qp_config_.planar_vx_weight);
  weights(1, 1) = positiveWeight(qp_config_.planar_vy_weight);
  weights(2, 2) = positiveWeight(qp_config_.planar_wz_weight);

  const Eigen::Matrix3d front_constraint = wheelConstraintMatrix(qp_config_.front_wheel_x);
  const Eigen::Matrix3d rear_constraint = wheelConstraintMatrix(qp_config_.rear_wheel_x);
  const Eigen::Matrix3d system =
    weights + front_multiplier * front_constraint + rear_multiplier * rear_constraint;

  Eigen::Vector3d desired;
  desired << command.x, command.y, command.yaw;
  const Eigen::Vector3d rhs = weights * desired;
  const Eigen::LDLT<Eigen::Matrix3d> solver(system);
  if (solver.info() != Eigen::Success) {
    return false;
  }

  const Eigen::Vector3d projected = solver.solve(rhs);
  if (!projected.allFinite()) {
    return false;
  }

  result.x = projected.x();
  result.y = projected.y();
  result.yaw = projected.z();
  return true;
}

bool TwoWDTwoWSControllerCore::solveSingleActiveProjection(
  const PlanarVelocity & command,
  const bool front_active,
  PlanarVelocity & result) const
{
  const double active_wheel_x = front_active ? qp_config_.front_wheel_x : qp_config_.rear_wheel_x;
  const double max_linear_speed = qp_config_.max_drive_velocity * qp_config_.wheel_radius;
  const double max_speed_squared = max_linear_speed * max_linear_speed;
  const double tolerance = positiveTolerance(qp_config_.planar_projection_tolerance);

  double high = 1.0;
  PlanarVelocity candidate;
  for (std::size_t i = 0; i < 80; ++i) {
    const bool solved = front_active ?
      projectVelocityWithMultipliers(command, high, 0.0, candidate) :
      projectVelocityWithMultipliers(command, 0.0, high, candidate);
    if (!solved) {
      return false;
    }
    if (wheelSpeedSquared(candidate, active_wheel_x) <= max_speed_squared) {
      break;
    }
    high *= 2.0;
    if (!std::isfinite(high)) {
      return false;
    }
  }
  if (wheelSpeedSquared(candidate, active_wheel_x) > max_speed_squared + tolerance) {
    return false;
  }
  result = candidate;

  double low = 0.0;
  for (std::size_t i = 0; i < 80; ++i) {
    const double mid = 0.5 * (low + high);
    const bool solved = front_active ?
      projectVelocityWithMultipliers(command, mid, 0.0, candidate) :
      projectVelocityWithMultipliers(command, 0.0, mid, candidate);
    if (!solved) {
      return false;
    }
    if (wheelSpeedSquared(candidate, active_wheel_x) > max_speed_squared) {
      low = mid;
    } else {
      high = mid;
      result = candidate;
    }
  }

  return isLocalVelocityFeasible(result, tolerance);
}

bool TwoWDTwoWSControllerCore::solveBothActiveProjection(
  const PlanarVelocity & command,
  PlanarVelocity & result) const
{
  const double max_linear_speed = qp_config_.max_drive_velocity * qp_config_.wheel_radius;
  const double max_speed_squared = max_linear_speed * max_linear_speed;
  const double tolerance = positiveTolerance(qp_config_.planar_projection_tolerance);

  double front_multiplier = 1.0;
  double rear_multiplier = 1.0;
  PlanarVelocity candidate;
  if (!projectVelocityWithMultipliers(command, front_multiplier, rear_multiplier, candidate)) {
    return false;
  }

  double residual_norm = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < 40; ++i) {
    Eigen::Vector2d residual;
    residual << wheelSpeedSquared(candidate, qp_config_.front_wheel_x) - max_speed_squared,
      wheelSpeedSquared(candidate, qp_config_.rear_wheel_x) - max_speed_squared;
    residual_norm = residual.norm();
    if (residual_norm <= tolerance) {
      result = candidate;
      return isLocalVelocityFeasible(result, tolerance);
    }

    Eigen::Matrix3d weights = Eigen::Matrix3d::Zero();
    weights(0, 0) = positiveWeight(qp_config_.planar_vx_weight);
    weights(1, 1) = positiveWeight(qp_config_.planar_vy_weight);
    weights(2, 2) = positiveWeight(qp_config_.planar_wz_weight);
    const Eigen::Matrix3d front_constraint = wheelConstraintMatrix(qp_config_.front_wheel_x);
    const Eigen::Matrix3d rear_constraint = wheelConstraintMatrix(qp_config_.rear_wheel_x);
    const Eigen::Matrix3d system =
      weights + front_multiplier * front_constraint + rear_multiplier * rear_constraint;
    const Eigen::LDLT<Eigen::Matrix3d> solver(system);
    if (solver.info() != Eigen::Success) {
      return false;
    }

    Eigen::Vector3d candidate_vector;
    candidate_vector << candidate.x, candidate.y, candidate.yaw;
    const Eigen::Vector3d front_du = -solver.solve(front_constraint * candidate_vector);
    const Eigen::Vector3d rear_du = -solver.solve(rear_constraint * candidate_vector);
    if (!front_du.allFinite() || !rear_du.allFinite()) {
      return false;
    }

    Eigen::Matrix2d jacobian;
    jacobian(0, 0) = 2.0 * candidate_vector.dot(front_constraint * front_du);
    jacobian(0, 1) = 2.0 * candidate_vector.dot(front_constraint * rear_du);
    jacobian(1, 0) = 2.0 * candidate_vector.dot(rear_constraint * front_du);
    jacobian(1, 1) = 2.0 * candidate_vector.dot(rear_constraint * rear_du);
    const Eigen::FullPivLU<Eigen::Matrix2d> jacobian_solver(jacobian);
    if (!jacobian_solver.isInvertible()) {
      return false;
    }

    const Eigen::Vector2d step = jacobian_solver.solve(residual);
    if (!step.allFinite()) {
      return false;
    }

    bool accepted = false;
    double damping = 1.0;
    for (std::size_t j = 0; j < 12; ++j) {
      const double next_front_multiplier = std::max(0.0, front_multiplier - damping * step.x());
      const double next_rear_multiplier = std::max(0.0, rear_multiplier - damping * step.y());
      PlanarVelocity next_candidate;
      if (!projectVelocityWithMultipliers(
          command, next_front_multiplier, next_rear_multiplier, next_candidate))
      {
        damping *= 0.5;
        continue;
      }

      Eigen::Vector2d next_residual;
      next_residual << wheelSpeedSquared(next_candidate, qp_config_.front_wheel_x) - max_speed_squared,
        wheelSpeedSquared(next_candidate, qp_config_.rear_wheel_x) - max_speed_squared;
      if (next_residual.norm() < residual_norm) {
        front_multiplier = next_front_multiplier;
        rear_multiplier = next_rear_multiplier;
        candidate = next_candidate;
        accepted = true;
        break;
      }
      damping *= 0.5;
    }

    if (!accepted) {
      return false;
    }
  }

  result = candidate;
  return isLocalVelocityFeasible(result, tolerance);
}

std::array<double, 2> TwoWDTwoWSControllerCore::steeringAlignmentGate(
  const std::array<TwoWDTwoWSModuleState, 2> & state,
  const bool have_state,
  const std::array<TwoWDTwoWSWheelTarget, 2> & target) const
{
  if (!have_state) {
    return {0.0, 0.0};
  }

  std::array<double, 2> gate{0.0, 0.0};
  for (std::size_t i = 0; i < gate.size(); ++i) {
    const double steering_error =
      std::remainder(target[i].steering - state[i].steering_position, kTwoPi);
    gate[i] = std::max(0.0, std::cos(steering_error));
  }
  return gate;
}

std::array<double, 2> TwoWDTwoWSControllerCore::solveTorqueQP(
  const std::array<double, 4> & h,
  const std::array<double, 2> & g,
  const std::array<double, 2> & lower,
  const std::array<double, 2> & upper)
{
  Eigen::Matrix2d H;
  const double cross_term = 0.5 * (h[1] + h[2]);
  H << positiveWeight(h[0]), std::isfinite(cross_term) ? cross_term : 0.0,
    std::isfinite(cross_term) ? cross_term : 0.0, positiveWeight(h[3]);

  Eigen::Vector2d gradient;
  gradient << g[0], g[1];

  Eigen::Vector2d lower_bound;
  lower_bound << lower[0], lower[1];
  Eigen::Vector2d upper_bound;
  upper_bound << upper[0], upper[1];

  if (!H.allFinite() || !gradient.allFinite() || !finiteAndOrderedBounds(lower_bound, upper_bound)) {
    throw std::runtime_error("2WD-2WS module torque QP has invalid coefficients or bounds");
  }

  bool have_solution = false;
  double best_cost = std::numeric_limits<double>::infinity();
  Eigen::Vector2d best = Eigen::Vector2d::Zero();

  for (int first_status = -1; first_status <= 1; ++first_status) {
    for (int second_status = -1; second_status <= 1; ++second_status) {
      const std::array<int, 2> status{first_status, second_status};
      Eigen::Vector2d candidate = Eigen::Vector2d::Zero();
      std::vector<int> free_indices;
      free_indices.reserve(2);

      for (int index = 0; index < 2; ++index) {
        if (status[index] < 0) {
          candidate(index) = lower_bound(index);
        } else if (status[index] > 0) {
          candidate(index) = upper_bound(index);
        } else {
          free_indices.push_back(index);
        }
      }

      if (free_indices.size() == 1) {
        const int free_index = free_indices.front();
        const int fixed_index = 1 - free_index;
        candidate(free_index) =
          -(gradient(free_index) + H(free_index, fixed_index) * candidate(fixed_index)) /
          positiveWeight(H(free_index, free_index));
      } else if (free_indices.size() == 2) {
        const Eigen::LDLT<Eigen::Matrix2d> solver(H);
        if (solver.info() != Eigen::Success) {
          continue;
        }
        candidate = solver.solve(-gradient);
      }

      if (!candidate.allFinite() ||
        candidate.x() < lower_bound.x() - kActiveBoundTolerance ||
        candidate.x() > upper_bound.x() + kActiveBoundTolerance ||
        candidate.y() < lower_bound.y() - kActiveBoundTolerance ||
        candidate.y() > upper_bound.y() + kActiveBoundTolerance)
      {
        continue;
      }

      candidate.x() = std::clamp(candidate.x(), lower_bound.x(), upper_bound.x());
      candidate.y() = std::clamp(candidate.y(), lower_bound.y(), upper_bound.y());
      const double cost = quadraticCost(H, gradient, candidate);
      if (std::isfinite(cost) && (!have_solution || cost < best_cost)) {
        have_solution = true;
        best_cost = cost;
        best = candidate;
      }
    }
  }

  if (!have_solution) {
    throw std::runtime_error("2WD-2WS module torque QP has no finite bounded solution");
  }

  return {best.x(), best.y()};
}

TwoWDTwoWSModuleTorque TwoWDTwoWSControllerCore::solveModuleQP(
  const TwoWDTwoWSModuleState & state,
  const double desired_steering,
  const double desired_drive_velocity,
  const double desired_drive_force,
  const double normal_force,
  const double dt)
{
  const double steering_inertia = qp_config_.steering_inertia_z + qp_config_.drive_inertia_z;
  const double steering_error =
    std::remainder(desired_steering - state.steering_position, kTwoPi);
  const double steering_target = state.steering_position + steering_error;

  double friction_direction = 0.0;
  if (std::abs(state.steering_velocity) > qp_config_.friction_velocity_deadband) {
    friction_direction = signedDirection(state.steering_velocity);
  } else if (std::abs(steering_error) > 1.0e-6) {
    friction_direction = signedDirection(steering_error);
  }

  const double gyroscopic_torque =
    qp_config_.drive_inertia_y * state.drive_velocity * state.steering_velocity;
  const double torsional_friction_torque =
    -friction_direction * kHertzianTorsionFactor * qp_config_.friction_mu *
    normal_force * qp_config_.contact_patch_radius;
  const double steering_disturbance = gyroscopic_torque + torsional_friction_torque;

  const double steering_acceleration_per_torque = 1.0 / steering_inertia;
  const double steering_position_per_torque =
    0.5 * dt * dt * steering_acceleration_per_torque;
  const double steering_position_constant =
    state.steering_position + dt * state.steering_velocity +
    0.5 * dt * dt * steering_disturbance / steering_inertia;
  const double steering_cost_constant = steering_position_constant - steering_target;
  const double steering_velocity_constant =
    state.steering_velocity + dt * steering_disturbance / steering_inertia;
  const double steering_velocity_per_torque =
    dt * steering_acceleration_per_torque;

  const double drive_velocity_per_torque = dt / qp_config_.drive_inertia_y;
  const double drive_cost_constant = state.drive_velocity - desired_drive_velocity;
  const double drive_force_per_torque = 1.0 / qp_config_.wheel_radius;
  const double drive_force_cost_constant = -desired_drive_force;

  const auto steering_bounds = velocityLimitedTorqueBounds(
    qp_config_.max_steering_torque, steering_velocity_constant,
    steering_velocity_per_torque, qp_config_.max_steering_velocity);
  const auto drive_bounds = velocityLimitedTorqueBounds(
    qp_config_.max_drive_torque, state.drive_velocity,
    drive_velocity_per_torque, qp_config_.max_drive_velocity);

  const std::array<double, 4> h{
    2.0 * (
      qp_config_.qp_steering_angle_weight * steering_position_per_torque *
      steering_position_per_torque + qp_config_.qp_steering_torque_weight),
    0.0,
    0.0,
    2.0 * (
      qp_config_.qp_drive_velocity_weight * drive_velocity_per_torque *
      drive_velocity_per_torque +
      qp_config_.qp_drive_force_weight * drive_force_per_torque *
      drive_force_per_torque + qp_config_.qp_drive_torque_weight)
  };
  const std::array<double, 2> g{
    2.0 * qp_config_.qp_steering_angle_weight *
    steering_position_per_torque * steering_cost_constant,
    2.0 * (
      qp_config_.qp_drive_velocity_weight *
      drive_velocity_per_torque * drive_cost_constant +
      qp_config_.qp_drive_force_weight *
      drive_force_per_torque * drive_force_cost_constant)
  };
  const std::array<double, 2> lower{steering_bounds.first, drive_bounds.first};
  const std::array<double, 2> upper{steering_bounds.second, drive_bounds.second};
  const auto solution = solveTorqueQP(h, g, lower, upper);

  TwoWDTwoWSModuleTorque torque;
  torque.steering_feedforward = solution[0];
  torque.drive_feedforward = solution[1];
  torque.steering_feedback = steering_pd_.compute(
    steering_target, state.steering_position, 0.0, state.steering_velocity);
  torque.drive_feedback = drive_pd_.compute(
    desired_drive_velocity, state.drive_velocity, 0.0, 0.0);
  torque.steering_command = std::clamp(
    torque.steering_feedforward + torque.steering_feedback,
    -qp_config_.max_steering_torque, qp_config_.max_steering_torque);
  torque.drive_command = std::clamp(
    torque.drive_feedforward + torque.drive_feedback,
    -qp_config_.max_drive_torque, qp_config_.max_drive_torque);

  if ((state.steering_velocity >= qp_config_.max_steering_velocity &&
    torque.steering_command > 0.0) ||
    (state.steering_velocity <= -qp_config_.max_steering_velocity &&
    torque.steering_command < 0.0))
  {
    torque.steering_command = 0.0;
  }
  if ((state.drive_velocity >= qp_config_.max_drive_velocity && torque.drive_command > 0.0) ||
    (state.drive_velocity <= -qp_config_.max_drive_velocity && torque.drive_command < 0.0))
  {
    torque.drive_command = 0.0;
  }
  return torque;
}

TwoWDTwoWSController::TwoWDTwoWSController(
  const std::string & controller_config_path,
  const std::string & model_info_path,
  RobotBackEndInterface & robot_backend,
  TwoWDTwoWSJointNames joint_names,
  const double running_hz)
: TwoWDTwoWSController(
    loadConfig(controller_config_path, model_info_path),
    robot_backend,
    std::move(joint_names),
    running_hz)
{
}

TwoWDTwoWSController::TwoWDTwoWSController(
  RuntimeConfig runtime_config,
  RobotBackEndInterface & robot_backend,
  TwoWDTwoWSJointNames joint_names,
  const double running_hz)
: core_(runtime_config.controller),
  robot_backend_(robot_backend),
  joint_names_(std::move(joint_names)),
  nominal_dt_(runtime_config.controller.qp.qp_dt),
  normal_force_per_wheel_(runtime_config.normal_force_per_wheel),
  command_timeout_(runtime_config.command_timeout)
{
  if (!std::isfinite(running_hz) || running_hz <= 0.0) {
    throw std::invalid_argument("2WD-2WS controller rate must be positive and finite");
  }
  if (!std::isfinite(nominal_dt_) || nominal_dt_ <= 0.0) {
    throw std::invalid_argument("2WD-2WS nominal timestep must be positive and finite");
  }
  if (!std::isfinite(normal_force_per_wheel_) || normal_force_per_wheel_ < 0.0) {
    throw std::invalid_argument("2WD-2WS normal force must be finite and non-negative");
  }
  if (!std::isfinite(command_timeout_) || command_timeout_ <= 0.0) {
    throw std::invalid_argument("2WD-2WS command timeout must be positive and finite");
  }
  if (joint_names_.local_frame.empty()) {
    throw std::invalid_argument("2WD-2WS local frame must not be empty");
  }

  period_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(1.0 / running_hz));
  if (period_.count() <= 0) {
    throw std::invalid_argument("2WD-2WS controller period is below clock resolution");
  }

  const auto backend_joint_names = robot_backend_.getJointNames();
  std::unordered_map<std::string, std::size_t> index_by_name;
  index_by_name.reserve(backend_joint_names.size());
  for (std::size_t index = 0; index < backend_joint_names.size(); ++index) {
    index_by_name.emplace(backend_joint_names[index], index);
  }

  std::unordered_set<std::string> owned_joints;
  owned_joints.reserve(4);
  commanded_joint_names_.reserve(4);
  for (std::size_t module = 0; module < 2; ++module) {
    const auto steering = index_by_name.find(joint_names_.steering[module]);
    const auto drive = index_by_name.find(joint_names_.drive[module]);
    if (steering == index_by_name.end()) {
      throw std::invalid_argument(
              "2WD-2WS steering joint is absent from the robot interface: " +
              joint_names_.steering[module]);
    }
    if (drive == index_by_name.end()) {
      throw std::invalid_argument(
              "2WD-2WS drive joint is absent from the robot interface: " +
              joint_names_.drive[module]);
    }
    if (!owned_joints.insert(joint_names_.steering[module]).second ||
      !owned_joints.insert(joint_names_.drive[module]).second)
    {
      throw std::invalid_argument("2WD-2WS controller joint ownership contains a duplicate");
    }
    steering_indices_[module] = steering->second;
    drive_indices_[module] = drive->second;
    commanded_joint_names_.push_back(joint_names_.steering[module]);
    commanded_joint_names_.push_back(joint_names_.drive[module]);
  }
}

TwoWDTwoWSController::RuntimeConfig TwoWDTwoWSController::loadConfig(
  const std::string & controller_config_path,
  const std::string & model_info_path)
{
  RuntimeConfig loaded;

  const auto model_root = YAML::LoadFile(model_info_path);
  const auto model = model_root["/**"] ? model_root["/**"]["ros__parameters"] : YAML::Node();
  if (!model) {
    throw std::runtime_error("Model info config must contain /**/ros__parameters root");
  }

  auto & qp = loaded.controller.qp;
  const double gravity = readRequiredDouble(model, "gravity");
  const double wheel_foot_mass = readRequiredDouble(model, "wheel_foot_mass");
  loaded.command_timeout = readRequiredDouble(model, "command_timeout");
  loaded.normal_force_per_wheel = 0.5 * gravity * wheel_foot_mass;
  qp.wheel_radius = readOptionalDouble(model, "wheel_radius", qp.wheel_radius);
  qp.front_wheel_x = readOptionalDouble(model, "front_wheel_x", qp.front_wheel_x);
  qp.rear_wheel_x = readOptionalDouble(model, "rear_wheel_x", qp.rear_wheel_x);
  qp.max_drive_velocity =
    readOptionalDouble(model, "max_drive_velocity", qp.max_drive_velocity);
  qp.max_drive_torque = readOptionalDouble(model, "max_drive_torque", qp.max_drive_torque);
  qp.max_steering_velocity =
    readOptionalDouble(model, "max_steering_velocity", qp.max_steering_velocity);
  qp.max_steering_torque =
    readOptionalDouble(model, "max_steering_torque", qp.max_steering_torque);
  qp.steering_inertia_z =
    readOptionalDouble(model, "steering_inertia_z", qp.steering_inertia_z);
  qp.drive_inertia_z = readOptionalDouble(model, "drive_inertia_z", qp.drive_inertia_z);
  qp.drive_inertia_y = readOptionalDouble(model, "drive_inertia_y", qp.drive_inertia_y);
  qp.contact_patch_radius =
    readOptionalDouble(model, "contact_patch_radius", qp.contact_patch_radius);
  qp.friction_mu = readOptionalDouble(model, "friction_mu", qp.friction_mu);

  const auto controller_root = YAML::LoadFile(controller_config_path);
  const auto controller = controller_root["2WD2WSQPController"];
  if (!controller) {
    throw std::runtime_error("QP config must contain 2WD2WSQPController root");
  }

  qp.minimum_steering_speed =
    readOptionalDouble(controller, "minimum_steering_speed", qp.minimum_steering_speed);
  qp.max_drive_acceleration =
    readOptionalDouble(controller, "max_drive_acceleration", qp.max_drive_acceleration);
  qp.qp_dt = readOptionalDouble(controller, "qp_dt", qp.qp_dt);
  qp.friction_velocity_deadband =
    readOptionalDouble(
    controller, "friction_velocity_deadband", qp.friction_velocity_deadband);
  qp.qp_steering_angle_weight =
    readOptionalDouble(
    controller, "qp_steering_angle_weight", qp.qp_steering_angle_weight);
  qp.qp_drive_velocity_weight =
    readOptionalDouble(
    controller, "qp_drive_velocity_weight", qp.qp_drive_velocity_weight);
  qp.qp_drive_force_weight =
    readOptionalDouble(
    controller, "qp_drive_force_weight", qp.qp_drive_force_weight);
  qp.qp_steering_torque_weight =
    readOptionalDouble(
    controller, "qp_steering_torque_weight", qp.qp_steering_torque_weight);
  qp.qp_drive_torque_weight =
    readOptionalDouble(
    controller, "qp_drive_torque_weight", qp.qp_drive_torque_weight);
  qp.steering_reverse_hysteresis_rad =
    readOptionalDouble(
    controller, "steering_reverse_hysteresis_rad", qp.steering_reverse_hysteresis_rad);
  const auto projection = controller["planar_velocity_projection"];
  if (projection) {
    qp.enable_planar_velocity_projection =
      readOptionalBool(projection, "enabled", qp.enable_planar_velocity_projection);
    qp.planar_vx_weight =
      readOptionalDouble(projection, "vx_weight", qp.planar_vx_weight);
    qp.planar_vy_weight =
      readOptionalDouble(projection, "vy_weight", qp.planar_vy_weight);
    qp.planar_wz_weight =
      readOptionalDouble(projection, "wz_weight", qp.planar_wz_weight);
    qp.planar_projection_tolerance =
      readOptionalDouble(projection, "tolerance", qp.planar_projection_tolerance);
  }
  qp.enable_planar_velocity_projection =
    readOptionalBool(controller, "planar_velocity_projection_enabled", qp.enable_planar_velocity_projection);
  qp.planar_vx_weight =
    readOptionalDouble(controller, "planar_velocity_projection_vx_weight", qp.planar_vx_weight);
  qp.planar_vy_weight =
    readOptionalDouble(controller, "planar_velocity_projection_vy_weight", qp.planar_vy_weight);
  qp.planar_wz_weight =
    readOptionalDouble(controller, "planar_velocity_projection_wz_weight", qp.planar_wz_weight);
  qp.planar_projection_tolerance =
    readOptionalDouble(controller, "planar_velocity_projection_tolerance", qp.planar_projection_tolerance);

  auto & pd = loaded.controller.pd;
  pd.steering = PDJointConfig{
    "lower_steering",
    readOptionalDouble(controller, "steering_feedback_kp", 0.0),
    readOptionalDouble(controller, "steering_feedback_kd", 0.0),
    0.0,
    qp.max_steering_torque};
  pd.drive = PDJointConfig{
    "lower_drive",
    readOptionalDouble(controller, "drive_feedback_kp", 0.0),
    readOptionalDouble(controller, "drive_feedback_kd", 0.0),
    0.0,
    qp.max_drive_torque};

  return loaded;
}

TwoWDTwoWSController::~TwoWDTwoWSController()
{
  stop();
}

void TwoWDTwoWSController::start()
{
  if (running_.load()) {
    return;
  }
  if (worker_.joinable()) {
    worker_.join();
  }

  {
    std::lock_guard<std::mutex> lock(worker_exception_mutex_);
    worker_exception_ = nullptr;
  }
  {
    std::lock_guard<std::mutex> lock(output_mutex_);
    last_output_ = {};
    have_output_ = false;
  }
  core_.reset();
  stop_requested_.store(false);
  running_.store(true);
  try {
    worker_ = std::thread(&TwoWDTwoWSController::controllerLoop, this);
  } catch (...) {
    running_.store(false);
    throw;
  }
}

void TwoWDTwoWSController::stop()
{
  stop_requested_.store(true);
  if (worker_.joinable()) {
    worker_.join();
  }
  running_.store(false);
  publishZeroTorques();
}

bool TwoWDTwoWSController::isRunning() const noexcept
{
  return running_.load();
}

void TwoWDTwoWSController::rethrowWorkerException() const
{
  std::lock_guard<std::mutex> lock(worker_exception_mutex_);
  if (worker_exception_ != nullptr) {
    std::rethrow_exception(worker_exception_);
  }
}

void TwoWDTwoWSController::setLocalVelocityCommand(const PlanarVelocity & command)
{
  if (!std::isfinite(command.x) || !std::isfinite(command.y) || !std::isfinite(command.yaw)) {
    throw std::invalid_argument("2WD-2WS local velocity command contains a non-finite value");
  }

  std::lock_guard<std::mutex> lock(command_mutex_);
  local_velocity_command_ = command;
  ++command_sequence_;
}

bool TwoWDTwoWSController::getLastOutput(TwoWDTwoWSControllerOutput & output) const
{
  std::lock_guard<std::mutex> lock(output_mutex_);
  if (!have_output_) {
    return false;
  }
  output = last_output_;
  return true;
}

const std::string & TwoWDTwoWSController::localFrame() const noexcept
{
  return joint_names_.local_frame;
}

void TwoWDTwoWSController::controllerLoop()
{
  double previous_state_time = std::numeric_limits<double>::quiet_NaN();
  double last_command_time = 0.0;
  std::uint64_t applied_command_sequence = 0;
  bool have_active_command = false;
  auto next_wakeup = std::chrono::steady_clock::now();

  try {
    while (!stop_requested_.load()) {
      JointStates joint_states;
      BaseState base_state;
      if (robot_backend_.getRobotStates(joint_states, base_state)) {
        const double state_time = joint_states.observation_timestamp;
        const bool first_state = !std::isfinite(previous_state_time);
        const bool time_reset = !first_state && state_time < previous_state_time;
        if (first_state || time_reset || state_time > previous_state_time) {
          if (time_reset) {
            core_.reset();
            have_active_command = false;
          }

          PlanarVelocity command;
          std::uint64_t command_sequence = 0;
          {
            std::lock_guard<std::mutex> lock(command_mutex_);
            command = local_velocity_command_;
            command_sequence = command_sequence_;
          }
          if (command_sequence != applied_command_sequence) {
            applied_command_sequence = command_sequence;
            last_command_time = state_time;
            have_active_command = command_sequence != 0;
          }
          if (!have_active_command || state_time - last_command_time > command_timeout_) {
            command = {};
          }

          TwoWDTwoWSControllerInput input;
          input.desired_local_velocity = command;
          fillModuleState(joint_states, input.module_state);
          input.have_module_state = true;
          input.normal_force_per_wheel = normal_force_per_wheel_;
          input.dt = first_state || time_reset ? nominal_dt_ : state_time - previous_state_time;

          const auto output = core_.compute(input);
          publishTorques(output);
          {
            std::lock_guard<std::mutex> lock(output_mutex_);
            last_output_ = output;
            have_output_ = true;
          }
          previous_state_time = state_time;
        }
      }

      next_wakeup += period_;
      const auto now = std::chrono::steady_clock::now();
      if (now > next_wakeup + period_) {
        next_wakeup = now;
      }
      std::this_thread::sleep_until(next_wakeup);
    }
  } catch (...) {
    {
      std::lock_guard<std::mutex> lock(worker_exception_mutex_);
      worker_exception_ = std::current_exception();
    }
    std::cerr << "2WD-2WS controller thread for frame '" << joint_names_.local_frame <<
      "' stopped after an exception" << std::endl;
  }
  publishZeroTorques();
  running_.store(false);
}

void TwoWDTwoWSController::fillModuleState(
  const JointStates & joint_states,
  std::array<TwoWDTwoWSModuleState, 2> & module_state) const
{
  for (std::size_t module = 0; module < module_state.size(); ++module) {
    module_state[module].steering_position =
      joint_states.joint_position[steering_indices_[module]];
    module_state[module].steering_velocity =
      joint_states.joint_velocity[steering_indices_[module]];
    module_state[module].drive_velocity =
      joint_states.joint_velocity[drive_indices_[module]];
  }
}

void TwoWDTwoWSController::publishTorques(const TwoWDTwoWSControllerOutput & output)
{
  std::vector<double> torques;
  torques.reserve(4);
  for (const auto & module : output.module_torque) {
    torques.push_back(module.steering_command);
    torques.push_back(module.drive_command);
  }
  robot_backend_.setJointTorques(commanded_joint_names_, torques);
}

void TwoWDTwoWSController::publishZeroTorques() noexcept
{
  try {
    robot_backend_.setJointTorques(
      commanded_joint_names_, std::vector<double>(commanded_joint_names_.size(), 0.0));
  } catch (...) {
  }
}

}  // namespace ulh_robot_backend
