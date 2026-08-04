#include <pinocchio/fwd.hpp>

#include "humanoid_wb_mpc/cost/SlidingContactStabilizerCost.h"

#include <cmath>
#include <stdexcept>
#include <utility>

#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

namespace ocs2::humanoid {
namespace {

template <typename Scalar>
Scalar yawFromRotationMatrix(const Eigen::Matrix<Scalar, 3, 3>& rotation) {
  using std::atan2;
  return atan2(rotation(1, 0), rotation(0, 0));
}

}  // namespace

// ============================================================================
// Configuration
// ============================================================================

void SlidingContactStabilizerCost::Config::validate() const {
  if (xyWeight < 0.0 || yawWeight < 0.0 || commandDisableThreshold < 0.0) {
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
  initialize(mpcRobotModel.getStateDim(), mpcRobotModel.getInputDim(), 7, std::move(costName), modelSettings.modelFolderCppAd,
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
  const vector3_t referencePose = contactPlanarPose(targetState);

  vector_t parameters(7);
  parameters.head<3>() = referencePose;
  parameters(3) = std::sqrt(config_.xyWeight);
  parameters(4) = std::sqrt(config_.xyWeight);
  parameters(5) = std::sqrt(config_.yawWeight);
  parameters(6) = commandGate(targetState);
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

  const ad_scalar_t yaw = yawFromRotationMatrix(frameData.rotation());

  ad_vector_t errors(3);
  errors(0) = frameData.translation().x() - parameters(0);
  errors(1) = frameData.translation().y() - parameters(1);
  errors(2) = yaw - parameters(2);

  ad_vector_t sqrtWeights(3);
  sqrtWeights << parameters(3), parameters(4), parameters(5);
  return parameters(6) * errors.cwiseProduct(sqrtWeights);
}

// ============================================================================
// Reference Helpers
// ============================================================================

vector3_t SlidingContactStabilizerCost::contactPlanarPose(const vector_t& state) const {
  const pinocchio::Model& model = pinocchioInterface_.getModel();
  pinocchio::Data& data = pinocchioInterface_.getData();

  const vector_t q = mpcRobotModelPtr_->getGeneralizedCoordinates(state);
  pinocchio::forwardKinematics(model, data, q);
  const pinocchio::SE3 frameData = pinocchio::updateFramePlacement(model, data, frameID_);

  vector3_t planarPose = vector3_t::Zero();
  planarPose(0) = frameData.translation().x();
  planarPose(1) = frameData.translation().y();
  planarPose(2) = yawFromRotationMatrix(frameData.rotation());
  return planarPose;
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
