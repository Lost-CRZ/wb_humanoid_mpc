#include <pinocchio/fwd.hpp>

#include "humanoid_wb_mpc/cost/SlidingContactStabilizerCost.h"

#include <cmath>
#include <stdexcept>
#include <utility>

#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

namespace ocs2::humanoid {

// ============================================================================
// Configuration
// ============================================================================

void SlidingContactStabilizerCost::Config::validate() const {
  if (xyWeight < 0.0 || commandDisableThreshold < 0.0) {
    throw std::runtime_error("SlidingContactStabilizerCost weights and command gate must be non-negative");
  }
}

// ============================================================================
// Lifecycle
// ============================================================================

SlidingContactStabilizerCost::SlidingContactStabilizerCost(const SwitchedModelReferenceManager& referenceManager,
                                                           Config config,
                                                           const PinocchioInterface& pinocchioInterface,
                                                           const WBAccelMpcRobotModel<scalar_t>& mpcRobotModel,
                                                           const WBAccelMpcRobotModel<ad_scalar_t>& mpcRobotModelAD,
                                                           size_t contactIndex,
                                                           std::string costName,
                                                           const ModelSettings& modelSettings)
    : StateInputCostGaussNewtonAd(),
      referenceManagerPtr_(&referenceManager),
      config_(config),
      contactIndex_(contactIndex),
      frameID_(pinocchioInterface.getModel().getFrameId(modelSettings.contactNames[contactIndex])),
      pinocchioInterface_(pinocchioInterface),
      pinocchioInterfaceCppAd_(pinocchioInterface.toCppAd()),
      mpcRobotModelPtr_(mpcRobotModel.clone()),
      mpcRobotModelADPtr_(mpcRobotModelAD.clone()) {
  config_.validate();
  initialize(mpcRobotModel.getStateDim(), mpcRobotModel.getInputDim(), 5, std::move(costName), modelSettings.modelFolderCppAd,
             modelSettings.recompileLibrariesCppAd, modelSettings.verboseCppAd);
}

SlidingContactStabilizerCost::SlidingContactStabilizerCost(const SlidingContactStabilizerCost& other)
    : StateInputCostGaussNewtonAd(other),
      referenceManagerPtr_(other.referenceManagerPtr_),
      config_(other.config_),
      contactIndex_(other.contactIndex_),
      frameID_(other.frameID_),
      pinocchioInterface_(other.pinocchioInterface_),
      pinocchioInterfaceCppAd_(other.pinocchioInterfaceCppAd_),
      mpcRobotModelPtr_(other.mpcRobotModelPtr_->clone()),
      mpcRobotModelADPtr_(other.mpcRobotModelADPtr_->clone()) {}

// ============================================================================
// OCS2 Cost API
// ============================================================================

bool SlidingContactStabilizerCost::isActive(scalar_t time) const {
  return config_.enabled() && referenceManagerPtr_->isInContact(time, contactIndex_);
}

vector_t SlidingContactStabilizerCost::getParameters(scalar_t time,
                                                     const TargetTrajectories& targetTrajectories,
                                                     const PreComputation& preComputation) const {
  (void)preComputation;

  const vector_t targetState = targetTrajectories.getDesiredState(time);
  const vector2_t referencePosition = contactPlanarPosition(targetState);

  vector_t parameters(5);
  parameters.head<2>() = referencePosition;
  parameters(2) = std::sqrt(config_.xyWeight);
  parameters(3) = std::sqrt(config_.xyWeight);
  parameters(4) = commandGate(targetState);
  return parameters;
}

ad_vector_t SlidingContactStabilizerCost::costVectorFunction(ad_scalar_t time,
                                                             const ad_vector_t& state,
                                                             const ad_vector_t& input,
                                                             const ad_vector_t& parameters) {
  (void)time;
  (void)input;

  const pinocchio::ModelTpl<ad_scalar_t>& model = pinocchioInterfaceCppAd_.getModel();
  pinocchio::DataTpl<ad_scalar_t>& data = pinocchioInterfaceCppAd_.getData();

  const ad_vector_t q = mpcRobotModelADPtr_->getGeneralizedCoordinates(state);
  pinocchio::forwardKinematics(model, data, q);
  const pinocchio::SE3Tpl<ad_scalar_t> frameData = pinocchio::updateFramePlacement(model, data, frameID_);

  ad_vector_t errors(2);
  errors(0) = frameData.translation().x() - parameters(0);
  errors(1) = frameData.translation().y() - parameters(1);

  ad_vector_t sqrtWeights(2);
  sqrtWeights << parameters(2), parameters(3);
  return parameters(4) * errors.cwiseProduct(sqrtWeights);
}

// ============================================================================
// Reference Helpers
// ============================================================================

vector2_t SlidingContactStabilizerCost::contactPlanarPosition(const vector_t& state) const {
  const pinocchio::Model& model = pinocchioInterface_.getModel();
  pinocchio::Data& data = pinocchioInterface_.getData();

  const vector_t q = mpcRobotModelPtr_->getGeneralizedCoordinates(state);
  pinocchio::forwardKinematics(model, data, q);
  const pinocchio::SE3 frameData = pinocchio::updateFramePlacement(model, data, frameID_);

  vector2_t planarPosition = vector2_t::Zero();
  planarPosition(0) = frameData.translation().x();
  planarPosition(1) = frameData.translation().y();
  return planarPosition;
}

scalar_t SlidingContactStabilizerCost::commandGate(const vector_t& targetState) const {
  if (config_.commandDisableThreshold <= 0.0) {
    return 1.0;
  }

  const vector6_t baseVelocity = mpcRobotModelPtr_->getBaseComVelocity(targetState);
  const scalar_t planarCommandNorm =
      std::sqrt(baseVelocity(0) * baseVelocity(0) + baseVelocity(1) * baseVelocity(1) + baseVelocity(3) * baseVelocity(3));
  return planarCommandNorm <= config_.commandDisableThreshold ? 1.0 : 0.0;
}

}  // namespace ocs2::humanoid
