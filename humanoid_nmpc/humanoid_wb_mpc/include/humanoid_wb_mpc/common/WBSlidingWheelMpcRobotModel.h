#pragma once

#include <cstddef>

#include "humanoid_wb_mpc/common/WBAccelMpcRobotModel.h"

namespace ocs2::humanoid {

// Whole-body MPC model for ULH sliding-wheel contact.
//
// Input layout keeps the legacy 6 slots per contact, but changes the first two
// slots from free horizontal force to commanded world-frame contact acceleration:
//   u_i = [a_contact_x, a_contact_y, Fz, Mx, My, Mz]
//
// The horizontal contact force is reconstructed by WBSlidingWheelDynamicsAD from
// the internal constrained dynamics and is not a free MPC decision variable.
//
// Main public API:
// - getContactPlanarAcceleration() reads the commanded planar contact acceleration.
// - getContactWrench() exposes only the directly commanded vertical/moment part.
// - setContactPlanarAcceleration() writes the acceleration slots explicitly.
template <typename SCALAR_T>
class WBSlidingWheelMpcRobotModelTpl : public WBAccelMpcRobotModel<SCALAR_T> {
 public:
  explicit WBSlidingWheelMpcRobotModelTpl(const ModelSettings& modelSettings) : WBAccelMpcRobotModel<SCALAR_T>(modelSettings) {}
  ~WBSlidingWheelMpcRobotModelTpl() override = default;
  WBSlidingWheelMpcRobotModelTpl* clone() const override { return new WBSlidingWheelMpcRobotModelTpl(*this); }

  size_t getContactPlanarAccelerationStartIndex(size_t contactIndex) const { return this->getContactWrenchStartIndices(contactIndex); }
  size_t getContactVerticalForceIndex(size_t contactIndex) const { return this->getContactWrenchStartIndices(contactIndex) + 2; }

  VECTOR2_T<SCALAR_T> getContactPlanarAcceleration(const VECTOR_T<SCALAR_T>& input, size_t contactIndex) const {
    assert(input.size() == this->input_dim);
    return input.segment(getContactPlanarAccelerationStartIndex(contactIndex), 2);
  }

  SCALAR_T getContactVerticalForce(const VECTOR_T<SCALAR_T>& input, size_t contactIndex) const {
    assert(input.size() == this->input_dim);
    return input(getContactVerticalForceIndex(contactIndex));
  }

  VECTOR6_T<SCALAR_T> getContactWrench(const VECTOR_T<SCALAR_T>& input, size_t contactIndex) const override {
    assert(input.size() == this->input_dim);
    VECTOR6_T<SCALAR_T> wrench = VECTOR6_T<SCALAR_T>::Zero();
    wrench(2) = getContactVerticalForce(input, contactIndex);
    wrench.tail(3) = this->getContactMoment(input, contactIndex);
    return wrench;
  }

  VECTOR3_T<SCALAR_T> getContactForce(const VECTOR_T<SCALAR_T>& input, size_t contactIndex) const override {
    assert(input.size() == this->input_dim);
    VECTOR3_T<SCALAR_T> force = VECTOR3_T<SCALAR_T>::Zero();
    force(2) = getContactVerticalForce(input, contactIndex);
    return force;
  }

  void setContactWrench(VECTOR_T<SCALAR_T>& input, const VECTOR6_T<SCALAR_T>& wrench, size_t contactIndex) const override {
    assert(input.size() == this->input_dim);
    input.segment(getContactPlanarAccelerationStartIndex(contactIndex), 2).setZero();
    input(getContactVerticalForceIndex(contactIndex)) = wrench(2);
    input.segment(this->getContactMomentStartIndices(contactIndex), 3) = wrench.tail(3);
  }

  void setContactForce(VECTOR_T<SCALAR_T>& input, const VECTOR3_T<SCALAR_T>& force, size_t contactIndex) const override {
    assert(input.size() == this->input_dim);
    input.segment(getContactPlanarAccelerationStartIndex(contactIndex), 2).setZero();
    input(getContactVerticalForceIndex(contactIndex)) = force(2);
  }

  void setContactPlanarAcceleration(VECTOR_T<SCALAR_T>& input,
                                    const VECTOR2_T<SCALAR_T>& acceleration,
                                    size_t contactIndex) const {
    assert(input.size() == this->input_dim);
    input.segment(getContactPlanarAccelerationStartIndex(contactIndex), 2) = acceleration;
  }

 private:
  WBSlidingWheelMpcRobotModelTpl(const WBSlidingWheelMpcRobotModelTpl& rhs) : WBAccelMpcRobotModel<SCALAR_T>(rhs) {}
};

using WBSlidingWheelMpcRobotModel = WBSlidingWheelMpcRobotModelTpl<scalar_t>;
using WBSlidingWheelMpcRobotModelAD = WBSlidingWheelMpcRobotModelTpl<ad_scalar_t>;

}  // namespace ocs2::humanoid
