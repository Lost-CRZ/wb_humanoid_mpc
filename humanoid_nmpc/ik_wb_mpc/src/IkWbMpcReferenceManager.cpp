#include "ik_wb_mpc/IkWbMpcReferenceManager.h"

#include <algorithm>
#include <stdexcept>
#include <utility>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <humanoid_common_mpc/gait/MotionPhaseDefinition.h>
#include <tf2/exceptions.h>

namespace ocs2::humanoid::ik_wb_mpc {
namespace {

Eigen::Affine3d transformMsgToEigen(const geometry_msgs::msg::TransformStamped& msg) {
  Eigen::Affine3d out = Eigen::Affine3d::Identity();
  out.translation() = Eigen::Vector3d(msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z);

  Eigen::Quaterniond q(msg.transform.rotation.w, msg.transform.rotation.x, msg.transform.rotation.y, msg.transform.rotation.z);
  if (q.norm() < 1e-9) {
    q = Eigen::Quaterniond::Identity();
  }
  out.linear() = q.normalized().toRotationMatrix();
  return out;
}

}  // namespace

IkWbMpcReferenceManager::IkWbMpcReferenceManager(std::shared_ptr<GaitSchedule> gaitSchedulePtr,
                                                 std::shared_ptr<SwingTrajectoryPlanner> swingTrajectoryPtr,
                                                 const PinocchioInterface& pinocchioInterface,
                                                 const MpcRobotModelBase<scalar_t>& mpcRobotModel,
                                                 std::unique_ptr<PlacoWholeBodyIkReference> ikReferencePtr,
                                                 std::shared_ptr<tf2_ros::Buffer> tfBuffer,
                                                 rclcpp::Clock::SharedPtr clock,
                                                 IkWbMpcReferenceManagerConfig config)
    : SwitchedModelReferenceManager(std::move(gaitSchedulePtr), std::move(swingTrajectoryPtr), pinocchioInterface, mpcRobotModel),
      ikReferencePtr_(std::move(ikReferencePtr)),
      tfBuffer_(std::move(tfBuffer)),
      clock_(std::move(clock)),
      config_(std::move(config)) {
  if (ikReferencePtr_ == nullptr) {
    throw std::invalid_argument("ikReferencePtr must not be null");
  }
  if (tfBuffer_ == nullptr) {
    throw std::invalid_argument("tfBuffer must not be null");
  }
}

IkTargetPoses IkWbMpcReferenceManager::lookupTargetPoses() const {
  IkTargetPoses targets;

  auto lookup = [this](const std::string& targetFrame) -> std::optional<Eigen::Affine3d> {
    try {
      return transformMsgToEigen(tfBuffer_->lookupTransform(config_.baseFrame, targetFrame, tf2::TimePointZero));
    } catch (const tf2::TransformException& e) {
      RCLCPP_WARN_THROTTLE(rclcpp::get_logger("ik_wb_mpc_reference_manager"), *clock_, 2000, "Waiting for IK target TF %s -> %s: %s",
                           config_.baseFrame.c_str(), targetFrame.c_str(), e.what());
      return std::nullopt;
    }
  };

  targets.left = lookup(config_.leftTargetFrame);
  targets.right = lookup(config_.rightTargetFrame);
  return targets;
}

void IkWbMpcReferenceManager::modifyReferences(scalar_t initTime,
                                               scalar_t finalTime,
                                               const vector_t& initState,
                                               size_t initMode,
                                               TargetTrajectories& targetTrajectories,
                                               ModeSchedule& modeSchedule) {
  (void)initMode;

  const scalar_t horizon = finalTime - initTime;
  const scalar_t schedulePadding = std::max(horizon, static_cast<scalar_t>(1e-3));
  modeSchedule = ModeSchedule({initTime - schedulePadding, finalTime + schedulePadding}, {STANCE, STANCE, STANCE});
  modeSchedule_ = modeSchedule;

  const IkRolloutResult ikRollout = ikReferencePtr_->compute(initState, initTime, horizon, lookupTargetPoses());

  vector_array_t stateTrajectory;
  stateTrajectory.reserve(ikRollout.timeTrajectory.size());
  vector_array_t inputTrajectory;
  inputTrajectory.reserve(ikRollout.timeTrajectory.size());

  const vector6_t basePose = mpcRobotModelPtr_->getBasePose(initState);
  const vector6_t zeroBaseVelocity = vector6_t::Zero();

  for (size_t i = 0; i < ikRollout.timeTrajectory.size(); ++i) {
    vector_t targetState = vector_t::Zero(mpcRobotModelPtr_->getStateDim());
    targetState << basePose, ikRollout.qTrajectory[i], zeroBaseVelocity, ikRollout.dqTrajectory[i];
    stateTrajectory.push_back(targetState);
    inputTrajectory.push_back(vector_t::Zero(mpcRobotModelPtr_->getInputDim()));
  }

  targetTrajectories = TargetTrajectories(ikRollout.timeTrajectory, std::move(stateTrajectory), std::move(inputTrajectory));

  previousGroundHeightEstimate_ = 0.0;
  swingTrajectoryPtr_->update(modeSchedule, 0.0);
}

}  // namespace ocs2::humanoid::ik_wb_mpc
