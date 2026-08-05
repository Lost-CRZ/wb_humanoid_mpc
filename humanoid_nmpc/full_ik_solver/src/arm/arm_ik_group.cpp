#include "full_ik_solver/arm/arm_ik_group.hpp"

namespace full_ik_solver
{

ArmIkGroup::ArmIkGroup(const FullIkConfig & config)
{
  for (const Side side : allSides()) {
    bySide(workers_, side) = std::make_unique<ArmIkWorker>(
      sideName(side) + " arm", config.armParams(side), config.arm_candidate_check);
  }
}

ArmIkGroup::~ArmIkGroup()
{
  stop();
}

// ============================================================================
// Arm Worker Thread Lifecycle
// ============================================================================

void ArmIkGroup::start()
{
  for (const Side side : allSides()) {
    worker(side).start();
  }
}

void ArmIkGroup::stop()
{
  for (const Side side : allSides()) {
    if (bySide(workers_, side)) {
      worker(side).stop();
    }
  }
}

// ============================================================================
// Arm Target Update And Sampling
// ============================================================================

SideArray<std::string> ArmIkGroup::updateTargetsAndSample(
  const FullIkInput & input,
  const Eigen::Affine3d & torso_world,
  const std::optional<Eigen::Affine3d> & anchor_world,
  const JointState & seed,
  JointState & selected,
  JointState & velocities)
{
  SideArray<std::string> status;
  const Eigen::Affine3d world_torso = torso_world.inverse();

  for (const Side side : allSides()) {
    ArmIkWorker & side_worker = worker(side);
    side_worker.setSeedIfUninitialized(seed.arm(side));

    const std::optional<Eigen::Affine3d> hand_target =
      input.handTarget(side).has_value() ?
      std::optional<Eigen::Affine3d>(world_torso * anchor_world.value_or(Eigen::Affine3d::Identity()) * input.handTarget(side).value()) :
      std::nullopt;
    const std::optional<Eigen::Vector3d> elbow_target =
      input.elbowTarget(side).has_value() ?
      std::optional<Eigen::Vector3d>(
        (world_torso * anchor_world.value_or(Eigen::Affine3d::Identity()) * input.elbowTarget(side).value()).translation()) :
      std::nullopt;

    if (!hand_target.has_value()) {
      selected.arm(side) = seed.arm(side);
      velocities.arm(side).assign(seed.arm(side).size(), 0.0);
      side_worker.setTarget(std::nullopt, std::nullopt);
      bySide(status, side) = "default: current seed, no target";
      continue;
    }

    side_worker.setTarget(hand_target, elbow_target);
    selected.arm(side) = side_worker.latestPositions();
    velocities.arm(side) = side_worker.latestVelocities();
    bySide(status, side) = side_worker.latestStatus();
  }

  return status;
}

ArmIkWorker & ArmIkGroup::worker(Side side)
{
  return *bySide(workers_, side);
}

}  // namespace full_ik_solver
