#pragma once

#include <array>
#include <string>

#include <ocs2_core/dynamics/SystemDynamicsBaseAD.h>
#include <ocs2_pinocchio_interface/PinocchioInterface.h>

#include "humanoid_common_mpc/common/ModelSettings.h"
#include "humanoid_wb_mpc/common/WBSlidingWheelMpcRobotModel.h"

namespace ocs2::humanoid {

// AD system dynamics for ULH sliding-wheel contact.
//
// Input:
// - State [q_b, q_j, qd_b, qd_j].
// - Sliding-wheel input with commanded world-frame planar contact acceleration,
//   vertical force, contact moment, and joint accelerations.
//
// Output:
// - OCS2 flow map using internally reconstructed horizontal contact forces.
//
// Main public API:
// - systemFlowMap() returns the state derivative for the sliding-wheel OCP.
// - reconstructSlidingWheelContactWrenches() exposes the same force convention
//   for MRT inverse dynamics and lower-wheel force tracking.
class WBSlidingWheelDynamicsAD final : public SystemDynamicsBaseAD {
 public:
  WBSlidingWheelDynamicsAD(const PinocchioInterface& pinocchioInterface,
                           WBSlidingWheelMpcRobotModelAD& mpcRobotModel,
                           const std::string& modelName,
                           const ModelSettings& modelSettings);

  ~WBSlidingWheelDynamicsAD() override = default;

  WBSlidingWheelDynamicsAD(const WBSlidingWheelDynamicsAD& rhs) = default;

  WBSlidingWheelDynamicsAD* clone() const override { return new WBSlidingWheelDynamicsAD(*this); }

  ad_vector_t systemFlowMap(ad_scalar_t time,
                            const ad_vector_t& state,
                            const ad_vector_t& input,
                            const ad_vector_t& parameters) const override;

 private:
  PinocchioInterfaceCppAd pinInterfaceCppAd_;
  WBSlidingWheelMpcRobotModelAD& mpcRobotModel_;
};

template <typename SCALAR_T>
std::array<VECTOR6_T<SCALAR_T>, N_CONTACTS> reconstructSlidingWheelContactWrenches(
    const VECTOR_T<SCALAR_T>& state,
    const VECTOR_T<SCALAR_T>& input,
    const PinocchioInterfaceTpl<SCALAR_T>& pinInterface,
    WBSlidingWheelMpcRobotModelTpl<SCALAR_T>& mpcRobotModel);

template <typename SCALAR_T>
VECTOR6_T<SCALAR_T> computeSlidingWheelBaseAcceleration(
    const VECTOR_T<SCALAR_T>& state,
    const VECTOR_T<SCALAR_T>& input,
    const PinocchioInterfaceTpl<SCALAR_T>& pinInterface,
    WBSlidingWheelMpcRobotModelTpl<SCALAR_T>& mpcRobotModel);

template <typename SCALAR_T>
VECTOR_T<SCALAR_T> computeSlidingWheelGeneralizedAccelerations(
    const VECTOR_T<SCALAR_T>& state,
    const VECTOR_T<SCALAR_T>& input,
    const PinocchioInterfaceTpl<SCALAR_T>& pinInterface,
    WBSlidingWheelMpcRobotModelTpl<SCALAR_T>& mpcRobotModel);

template <typename SCALAR_T>
VECTOR_T<SCALAR_T> computeSlidingWheelStateDerivative(
    const VECTOR_T<SCALAR_T>& state,
    const VECTOR_T<SCALAR_T>& input,
    const PinocchioInterfaceTpl<SCALAR_T>& pinInterface,
    WBSlidingWheelMpcRobotModelTpl<SCALAR_T>& mpcRobotModel);

template <typename SCALAR_T>
VECTOR_T<SCALAR_T> computeSlidingWheelJointTorques(
    const VECTOR_T<SCALAR_T>& state,
    const VECTOR_T<SCALAR_T>& input,
    PinocchioInterfaceTpl<SCALAR_T>& pinInterface,
    WBSlidingWheelMpcRobotModelTpl<SCALAR_T>& mpcRobotModel);

}  // namespace ocs2::humanoid
