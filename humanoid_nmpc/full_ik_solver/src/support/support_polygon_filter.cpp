#include "full_ik_solver/support/support_polygon_filter.hpp"

#include <algorithm>
#include <array>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace full_ik_solver
{
namespace
{

// ============================================================================
// Support Geometry Helpers
// ============================================================================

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
  for (const Eigen::Vector2d & point : points) {
    while (hull.size() >= 2 && cross(hull[hull.size() - 2], hull.back(), point) <= 0.0) {
      hull.pop_back();
    }
    hull.push_back(point);
  }

  const size_t lower_size = hull.size();
  for (auto it = points.rbegin() + 1; it != points.rend(); ++it) {
    while (hull.size() > lower_size && cross(hull[hull.size() - 2], hull.back(), *it) <= 0.0) {
      hull.pop_back();
    }
    hull.push_back(*it);
  }

  hull.pop_back();
  return hull;
}

std::vector<Eigen::Vector2d> footCorners(
  const Eigen::Affine3d & foot_pose,
  const SupportPolygonConfig & config)
{
  const double x_min = config.foot_x_min + config.com_margin;
  const double x_max = config.foot_x_max - config.com_margin;
  const double y_half = config.foot_y_half_width - config.com_margin;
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
  for (const Eigen::Vector3d & corner : local) {
    const Eigen::Vector3d world = foot_pose.translation() + rotation * corner;
    corners.emplace_back(world.x(), world.y());
  }
  return corners;
}

}  // namespace

SupportPolygonFilter::SupportPolygonFilter(const FullIkConfig & config)
: config_(config)
{
}

// ============================================================================
// Support Polygon Construction
// ============================================================================

std::vector<Eigen::Vector2d> SupportPolygonFilter::supportPolygon(const FootPoseSet & foot_world) const
{
  std::vector<Eigen::Vector2d> points;
  for (const Side side : allSides()) {
    std::vector<Eigen::Vector2d> side_points = footCorners(bySide(foot_world, side), config_.support);
    points.insert(points.end(), side_points.begin(), side_points.end());
  }
  return convexHull(std::move(points));
}

// ============================================================================
// Support Filter Layer
// ============================================================================

Eigen::Vector3d SupportPolygonFilter::apply(
  const LegTargetSet & targets,
  const JointState & seed,
  JointState & selected,
  JointState & accepted_positions,
  bool & accepted_arms,
  std::vector<Eigen::Vector2d> & support_polygon,
  FullBodyKinematicsInterface & kinematics,
  SolverMonitor & monitor) const
{
  support_polygon = supportPolygon(targets.foot_world);

  kinematics.setRobotState(targets.base_world, selected);
  Eigen::Vector3d com = kinematics.comWorld();
  bool support_ok = pointInsideConvexPolygon(Eigen::Vector2d(com.x(), com.y()), support_polygon);

  // Scale the arm update first so a useful partial update can survive when
  // the raw candidate moves CoM outside the stance polygon.
  if (!support_ok && config_.scale_arm_update_when_outside && accepted_arms) {
    const std::optional<ArmFilterResult> filtered =
      filterArmUpdateInsideSupport(targets.base_world, selected, accepted_positions, kinematics, support_polygon);
    if (filtered.has_value()) {
      for (const Side side : allSides()) {
        selected.arm(side) = filtered->arm(side);
      }

      kinematics.setRobotState(targets.base_world, selected);
      com = kinematics.comWorld();
      support_ok = pointInsideConvexPolygon(Eigen::Vector2d(com.x(), com.y()), support_polygon);

      std::ostringstream alpha_stream;
      alpha_stream << std::fixed << std::setprecision(2) << filtered->alpha;
      monitor.append("support filter scaled arm update alpha=" + alpha_stream.str());
    }
  }

  // If scaling cannot restore support, hold arm state so the failed candidate
  // cannot be published or fed into self-integration.
  if (!support_ok && config_.hold_arm_update_when_outside) {
    for (const Side side : allSides()) {
      selected.arm(side) = accepted_arms ? accepted_positions.arm(side) : seed.arm(side);
    }

    kinematics.setRobotState(targets.base_world, selected);
    com = kinematics.comWorld();
    support_ok = pointInsideConvexPolygon(Eigen::Vector2d(com.x(), com.y()), support_polygon);
    monitor.append("support filter held arm update");
  }

  if (support_ok) {
    for (const Side side : allSides()) {
      accepted_positions.arm(side) = selected.arm(side);
    }
    accepted_arms = true;
  } else {
    monitor.append("WARNING CoM outside support polygon");
  }

  return com;
}

std::optional<SupportPolygonFilter::ArmFilterResult> SupportPolygonFilter::filterArmUpdateInsideSupport(
  const Eigen::Affine3d & base_world,
  const JointState & candidate,
  const JointState & accepted_positions,
  FullBodyKinematicsInterface & kinematics,
  const std::vector<Eigen::Vector2d> & support_polygon) const
{
  JointState test = candidate;
  for (const Side side : allSides()) {
    test.arm(side) = accepted_positions.arm(side);
  }

  kinematics.setRobotState(base_world, test);
  Eigen::Vector3d com = kinematics.comWorld();
  if (!pointInsideConvexPolygon(Eigen::Vector2d(com.x(), com.y()), support_polygon)) {
    return std::nullopt;
  }

  double lower = 0.0;
  double upper = 1.0;

  // Bisection is enough because this filter scales one candidate arm update
  // direction. It is intentionally not a whole-body optimizer.
  for (int i = 0; i < config_.support.filter_iterations; ++i) {
    const double alpha = 0.5 * (lower + upper);
    test = candidate;
    for (const Side side : allSides()) {
      test.arm(side) = interpolateJoints(
        accepted_positions.arm(side),
        candidate.arm(side),
        alpha);
    }

    kinematics.setRobotState(base_world, test);
    com = kinematics.comWorld();
    if (pointInsideConvexPolygon(Eigen::Vector2d(com.x(), com.y()), support_polygon)) {
      lower = alpha;
    } else {
      upper = alpha;
    }
  }

  ArmFilterResult result;
  result.alpha = lower;
  for (const Side side : allSides()) {
    result.arm(side) = interpolateJoints(
      accepted_positions.arm(side),
      candidate.arm(side),
      lower);
  }
  return result;
}

}  // namespace full_ik_solver
