#pragma once

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>

#include <humanoid_common_mpc/reference_manager/SwitchedModelReferenceManager.h>

#include "ik_wb_mpc/PlacoWholeBodyIkReference.h"

namespace ocs2::humanoid::ik_wb_mpc {

struct IkWbMpcReferenceManagerConfig {
  std::string baseFrame = "torso_link";
  std::string leftTargetFrame = "g1_left_hand_target";
  std::string rightTargetFrame = "g1_right_hand_target";
};

class IkWbMpcReferenceManager final : public SwitchedModelReferenceManager {
 public:
  IkWbMpcReferenceManager(std::shared_ptr<GaitSchedule> gaitSchedulePtr,
                          std::shared_ptr<SwingTrajectoryPlanner> swingTrajectoryPtr,
                          const PinocchioInterface& pinocchioInterface,
                          const MpcRobotModelBase<scalar_t>& mpcRobotModel,
                          std::unique_ptr<PlacoWholeBodyIkReference> ikReferencePtr,
                          std::shared_ptr<tf2_ros::Buffer> tfBuffer,
                          rclcpp::Clock::SharedPtr clock,
                          IkWbMpcReferenceManagerConfig config);

 protected:
  void modifyReferences(scalar_t initTime,
                        scalar_t finalTime,
                        const vector_t& initState,
                        size_t initMode,
                        TargetTrajectories& targetTrajectories,
                        ModeSchedule& modeSchedule) override;

 private:
  IkTargetPoses lookupTargetPoses() const;

  std::unique_ptr<PlacoWholeBodyIkReference> ikReferencePtr_;
  std::shared_ptr<tf2_ros::Buffer> tfBuffer_;
  rclcpp::Clock::SharedPtr clock_;
  IkWbMpcReferenceManagerConfig config_;
};

}  // namespace ocs2::humanoid::ik_wb_mpc
