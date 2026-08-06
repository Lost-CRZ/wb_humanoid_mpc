#include "humanoid_wb_mpc/WBMpcSlidingContactInterface.h"

#include <iostream>
#include <stdexcept>
#include <string>
#include <utility>

#include <pinocchio/fwd.hpp>

#include <boost/filesystem/operations.hpp>
#include <boost/filesystem/path.hpp>
#include <boost/property_tree/info_parser.hpp>
#include <boost/property_tree/ptree.hpp>

#include <ocs2_core/misc/LoadData.h>
#include <ocs2_core/misc/Numerics.h>
#include <ocs2_core/soft_constraint/StateInputSoftConstraint.h>
#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematicsCppAd.h>

#include <humanoid_common_mpc/HumanoidCostConstraintFactory.h>
#include <humanoid_common_mpc/cost/StateInputQuadraticCost.h>
#include <humanoid_common_mpc/initialization/WeightCompInitializer.h>
#include <humanoid_common_mpc/pinocchio_model/createPinocchioModel.h>

#include "humanoid_wb_mpc/WBMpcPreComputation.h"
#include "humanoid_wb_mpc/constraint/EndEffectorDynamicsAccelerationsConstraint.h"
#include "humanoid_wb_mpc/constraint/JointMimicDynamicsConstraint.h"
#include "humanoid_wb_mpc/constraint/SwingLegVerticalConstraintCppAd.h"
#include "humanoid_wb_mpc/constraint/ZeroAccelerationConstraintCppAd.h"
#include "humanoid_wb_mpc/cost/EndEffectorDynamicsFootCost.h"
#include "humanoid_wb_mpc/cost/JointTorqueCostCppAd.h"
#include "humanoid_wb_mpc/cost/SlidingContactStabilizerCost.h"
#include "humanoid_wb_mpc/dynamics/WBAccelDynamicsAD.h"
#include "humanoid_wb_mpc/dynamics/WBSlidingWheelDynamicsAD.h"
#include "humanoid_wb_mpc/end_effector/PinocchioEndEffectorDynamicsCppAd.h"

namespace ocs2::humanoid {

namespace {

constexpr const char* kSlidingWheelDynamicsModelName = "sliding_wheel_damped_schur_dynamics";

}  // namespace

// ============================================================================
// Construction
// ============================================================================

WBMpcSlidingContactInterface::WBMpcSlidingContactInterface(const std::string& taskFile,
                                                           const std::string& urdfFile,
                                                           const std::string& referenceFile,
                                                           bool setupOCP,
                                                           InputMode inputMode)
    : taskFile_(taskFile),
      urdfFile_(urdfFile),
      referenceFile_(referenceFile),
      modelSettings_(taskFile, urdfFile, "wb_mpc_", "true"),
      inputMode_(inputMode) {
  const boost::filesystem::path taskFilePath(taskFile);
  const boost::filesystem::path urdfFilePath(urdfFile);
  const boost::filesystem::path referenceFilePath(referenceFile);

  if (!boost::filesystem::exists(taskFilePath)) {
    throw std::invalid_argument("[WBMpcSlidingContactInterface] Task file not found: " + taskFilePath.string());
  }
  if (!boost::filesystem::exists(urdfFilePath)) {
    throw std::invalid_argument("[WBMpcSlidingContactInterface] URDF file not found: " + urdfFilePath.string());
  }
  if (!boost::filesystem::exists(referenceFilePath)) {
    throw std::invalid_argument("[WBMpcSlidingContactInterface] targetCommand file not found: " + referenceFilePath.string());
  }

  std::cerr << "[WBMpcSlidingContactInterface] Loading task file: " << taskFilePath << std::endl;
  std::cerr << "[WBMpcSlidingContactInterface] Loading Pinocchio model from: " << urdfFilePath << std::endl;
  std::cerr << "[WBMpcSlidingContactInterface] Loading target command settings from: " << referenceFilePath << std::endl;

  loadData::loadCppDataType(taskFile, "interface.verbose", verbose_);

  ddpSettings_ = ddp::loadSettings(taskFile, "ddp", verbose_);
  mpcSettings_ = mpc::loadSettings(taskFile, "mpc", verbose_);
  rolloutSettings_ = rollout::loadSettings(taskFile, "rollout", verbose_);
  sqpSettings_ = sqp::loadSettings(taskFile, "multiple_shooting", verbose_);
  slidingContactConfig_ = loadSlidingContactConfig();

  pinocchioInterfacePtr_.reset(new PinocchioInterface(createCustomPinocchioInterface(taskFile, urdfFile, modelSettings_)));
  if (inputMode_ == InputMode::SlidingWheel) {
    mpcRobotModelPtr_.reset(new WBSlidingWheelMpcRobotModel(modelSettings_));
    mpcRobotModelADPtr_.reset(new WBSlidingWheelMpcRobotModelAD(modelSettings_));
  } else {
    mpcRobotModelPtr_.reset(new WBAccelMpcRobotModel<scalar_t>(modelSettings_));
    mpcRobotModelADPtr_.reset(new WBAccelMpcRobotModel<ad_scalar_t>(modelSettings_));
  }

  std::unique_ptr<SwingTrajectoryPlanner> swingTrajectoryPlanner(
      new SwingTrajectoryPlanner(loadSwingTrajectorySettings(taskFile, "swing_trajectory_config", verbose_), N_CONTACTS));

  referenceManagerPtr_ =
      std::make_shared<SwitchedModelReferenceManager>(GaitSchedule::loadGaitSchedule(referenceFile, modelSettings_, verbose_),
                                                      std::move(swingTrajectoryPlanner), *pinocchioInterfacePtr_, *mpcRobotModelPtr_);
  referenceManagerPtr_->setArmSwingReferenceActive(true);

  initialState_.setZero(mpcRobotModelPtr_->getStateDim());
  loadData::loadEigenMatrix(taskFile, "initialState", initialState_);

  if (setupOCP) {
    setupOptimalControlProblem();
  }
}

void WBMpcSlidingContactInterface::setSwitchedModelReferenceManager(std::shared_ptr<SwitchedModelReferenceManager> referenceManagerPtr) {
  if (problemPtr_ != nullptr) {
    throw std::runtime_error("setSwitchedModelReferenceManager must be called before setupOptimalControlProblem()");
  }
  if (referenceManagerPtr == nullptr) {
    throw std::invalid_argument("referenceManagerPtr must not be null");
  }
  referenceManagerPtr_ = std::move(referenceManagerPtr);
}

// ============================================================================
// OCP Assembly
// ============================================================================

void WBMpcSlidingContactInterface::setupOptimalControlProblem() {
  HumanoidCostConstraintFactory factory =
      HumanoidCostConstraintFactory(taskFile_, referenceFile_, *referenceManagerPtr_, *pinocchioInterfacePtr_, *mpcRobotModelPtr_,
                                    *mpcRobotModelADPtr_, modelSettings_, verbose_);

  problemPtr_.reset(new OptimalControlProblem);

  std::unique_ptr<SystemDynamicsBase> dynamicsPtr;
  if (inputMode_ == InputMode::SlidingWheel) {
    auto* slidingWheelModelAD = dynamic_cast<WBSlidingWheelMpcRobotModelAD*>(mpcRobotModelADPtr_.get());
    if (slidingWheelModelAD == nullptr) {
      throw std::logic_error("Sliding-wheel input mode requires WBSlidingWheelMpcRobotModelAD");
    }
    dynamicsPtr.reset(new WBSlidingWheelDynamicsAD(*pinocchioInterfacePtr_, *slidingWheelModelAD, kSlidingWheelDynamicsModelName,
                                                   modelSettings_));
  } else {
    dynamicsPtr.reset(new WBAccelDynamicsAD(*pinocchioInterfacePtr_, *mpcRobotModelADPtr_, "dynamics", modelSettings_));
  }
  problemPtr_->dynamicsPtr = std::move(dynamicsPtr);

  problemPtr_->costPtr->add("stateInputQuadraticCost",
                            inputMode_ == InputMode::SlidingWheel ? getStateInputQuadraticCost() :
                                                                    factory.getStateInputQuadraticCost());
  problemPtr_->finalCostPtr->add("terminalCost", factory.getTerminalCost());

  problemPtr_->stateSoftConstraintPtr->add("jointLimits", factory.getJointLimitsConstraint());
  problemPtr_->stateSoftConstraintPtr->add("FootCollisionSoftConstraint", factory.getFootCollisionConstraint());

  const EndEffectorDynamicsWeights footTrackingCostWeights =
      EndEffectorDynamicsWeights::getWeights(taskFile_, "task_space_foot_cost_weights.", verbose_);

  boost::property_tree::ptree pt;
  boost::property_tree::read_info(taskFile_, pt);
  const bool hasMimicJoints = loadData::containsPtreeValueFind(pt, "mimicJoints");

  for (size_t contactIndex = 0; contactIndex < N_CONTACTS; ++contactIndex) {
    const std::string& footName = modelSettings_.contactNames[contactIndex];

    std::unique_ptr<EndEffectorDynamics<scalar_t>> eeDynamicsPtr;
    eeDynamicsPtr.reset(new PinocchioEndEffectorDynamicsCppAd(*pinocchioInterfacePtr_, *mpcRobotModelADPtr_, {footName}, footName,
                                                              modelSettings_.modelFolderCppAd, modelSettings_.recompileLibrariesCppAd,
                                                              modelSettings_.verboseCppAd));

    if (inputMode_ != InputMode::SlidingWheel) {
      problemPtr_->softConstraintPtr->add(footName + "_frictionForceCone", factory.getFrictionForceConeConstraint(contactIndex));
    }
    problemPtr_->softConstraintPtr->add(footName + "_contactMomentXY",
                                        factory.getContactMomentXYConstraint(contactIndex, footName + "_contact_moment_XY_constraint"));
    problemPtr_->equalityConstraintPtr->add(footName + "_zeroWrench", factory.getZeroWrenchConstraint(contactIndex));
    problemPtr_->equalityConstraintPtr->add(footName + "_slidingContact", getSlidingStanceFootConstraint(*eeDynamicsPtr, contactIndex));
    problemPtr_->equalityConstraintPtr->add(footName + "_normalVelocity", getNormalVelocityConstraint(*eeDynamicsPtr, contactIndex));

    if (hasMimicJoints) {
      problemPtr_->equalityConstraintPtr->add(footName + "_kneeJointMimic", getJointMimicConstraint(contactIndex));
    }

    const std::string footTrackingCostName = footName + "_TaskSpaceTrackingCost";
    problemPtr_->costPtr->add(footTrackingCostName, std::unique_ptr<StateInputCost>(new EndEffectorDynamicsFootCost(
                                                        *referenceManagerPtr_, footTrackingCostWeights, *pinocchioInterfacePtr_,
                                                        *eeDynamicsPtr, *mpcRobotModelADPtr_, contactIndex, footTrackingCostName,
                                                        modelSettings_)));

    SlidingContactStabilizerCost::Config stabilizerConfig;
    stabilizerConfig.xyWeight = slidingContactConfig_.planarStabilizerWeight;
    stabilizerConfig.commandDisableThreshold = slidingContactConfig_.stabilizerCommandDisableThreshold;
    if (slidingContactConfig_.enabled && stabilizerConfig.enabled()) {
      const std::string stabilizerCostName = footName + "_SlidingContactXyStabilizerCost";
      problemPtr_->costPtr->add(stabilizerCostName, std::unique_ptr<StateInputCost>(new SlidingContactStabilizerCost(
                                                *referenceManagerPtr_, stabilizerConfig, *pinocchioInterfacePtr_, *mpcRobotModelPtr_,
                                                *mpcRobotModelADPtr_, contactIndex, stabilizerCostName, modelSettings_)));
    }
  }

  problemPtr_->preComputationPtr.reset(
      new WBMpcPreComputation(*pinocchioInterfacePtr_, *referenceManagerPtr_->getSwingTrajectoryPlanner(), *mpcRobotModelPtr_));

  rolloutPtr_.reset(new TimeTriggeredRollout(*problemPtr_->dynamicsPtr, rolloutSettings_));
  initializerPtr_.reset(new WeightCompInitializer(*pinocchioInterfacePtr_, *referenceManagerPtr_, *mpcRobotModelPtr_));
}

// ============================================================================
// Sliding Contact Constraint
// ============================================================================

WBMpcSlidingContactInterface::SlidingContactConfig WBMpcSlidingContactInterface::loadSlidingContactConfig() const {
  SlidingContactConfig config;

  boost::property_tree::ptree pt;
  boost::property_tree::read_info(taskFile_, pt);
  const std::string prefix = "sliding_wheel_contact.";

  loadData::loadPtreeValue(pt, config.enabled, prefix + "enabled", verbose_);
  loadData::loadPtreeValue(pt, config.wheelHeightOffset, prefix + "wheel_height_offset", verbose_);
  loadData::loadPtreeValue(pt, config.rollPitchGainScale, prefix + "roll_pitch_gain_scale", verbose_);
  loadData::loadPtreeValue(pt, config.zGainScale, prefix + "z_gain_scale", verbose_);
  loadData::loadPtreeValue(pt, config.planarStabilizerWeight, prefix + "planar_stabilizer_weight", verbose_);
  loadData::loadPtreeValue(pt, config.stabilizerCommandDisableThreshold, prefix + "stabilizer_command_disable_threshold", verbose_);
  loadData::loadPtreeValue(pt, config.planarAccelerationInputCostWeight, prefix + "planar_acceleration_input_cost_weight", verbose_);

  if (config.zGainScale < 0.0 || config.rollPitchGainScale < 0.0 || config.planarStabilizerWeight < 0.0 ||
      config.stabilizerCommandDisableThreshold < 0.0 || config.planarAccelerationInputCostWeight < 0.0) {
    throw std::runtime_error("sliding_wheel_contact gain scales must be non-negative");
  }

  if (verbose_) {
    std::cerr << "[WBMpcSlidingContactInterface] sliding_contact_enabled=" << config.enabled
              << " wheel_height_offset=" << config.wheelHeightOffset << " z_gain_scale=" << config.zGainScale
              << " roll_pitch_gain_scale=" << config.rollPitchGainScale
              << " planar_stabilizer_weight=" << config.planarStabilizerWeight
              << " stabilizer_command_disable_threshold=" << config.stabilizerCommandDisableThreshold
              << " planar_acceleration_input_cost_weight=" << config.planarAccelerationInputCostWeight << std::endl;
  }

  return config;
}

std::unique_ptr<StateInputCost> WBMpcSlidingContactInterface::getStateInputQuadraticCost() const {
  matrix_t Q(mpcRobotModelADPtr_->getStateDim(), mpcRobotModelADPtr_->getStateDim());
  loadData::loadEigenMatrix(taskFile_, "Q", Q);
  matrix_t R(mpcRobotModelADPtr_->getInputDim(), mpcRobotModelADPtr_->getInputDim());
  loadData::loadEigenMatrix(taskFile_, "R", R);

  if (inputMode_ == InputMode::SlidingWheel) {
    const auto* slidingWheelModel = dynamic_cast<const WBSlidingWheelMpcRobotModel*>(mpcRobotModelPtr_.get());
    if (slidingWheelModel == nullptr) {
      throw std::logic_error("Sliding-wheel input mode requires WBSlidingWheelMpcRobotModel");
    }
    for (size_t contactIndex = 0; contactIndex < N_CONTACTS; ++contactIndex) {
      const Eigen::Index accelerationStart =
          static_cast<Eigen::Index>(slidingWheelModel->getContactPlanarAccelerationStartIndex(contactIndex));
      R(accelerationStart, accelerationStart) = slidingContactConfig_.planarAccelerationInputCostWeight;
      R(accelerationStart + 1, accelerationStart + 1) = slidingContactConfig_.planarAccelerationInputCostWeight;
    }
  }

  return std::unique_ptr<StateInputCost>(
      new StateInputQuadraticCost(std::move(Q), std::move(R), *referenceManagerPtr_, *pinocchioInterfacePtr_, *mpcRobotModelPtr_));
}

std::unique_ptr<StateInputConstraint> WBMpcSlidingContactInterface::getSlidingStanceFootConstraint(
    const EndEffectorDynamics<scalar_t>& eeDynamics,
    size_t contactPointIndex) const {
  if (!slidingContactConfig_.enabled) {
    return getLockedStanceFootConstraint(eeDynamics, contactPointIndex);
  }

  const ModelSettings::FootConstraintConfig& footCfg = modelSettings_.footConstraintConfig;

  EndEffectorDynamicsAccelerationsConstraint::Config config;
  config.b.setZero(6);
  config.Ax.setZero(6, 6);
  config.Av.setZero(6, 6);
  config.Aa.setZero(6, 6);

  const scalar_t zGain = footCfg.positionErrorGain_z * slidingContactConfig_.zGainScale;
  if (!numerics::almost_eq(zGain, 0.0)) {
    config.b(2) = -zGain * slidingContactConfig_.wheelHeightOffset;
    config.Ax(2, 2) = zGain;
  }

  const scalar_t rollPitchGain = footCfg.orientationErrorGain * slidingContactConfig_.rollPitchGainScale;
  if (!numerics::almost_eq(rollPitchGain, 0.0)) {
    config.Ax(3, 3) = rollPitchGain;
    config.Ax(4, 4) = rollPitchGain;
  }

  config.Av(2, 2) = footCfg.linearVelocityErrorGain_z;
  config.Av(3, 3) = footCfg.angularVelocityErrorGain;
  config.Av(4, 4) = footCfg.angularVelocityErrorGain;
  config.Aa(2, 2) = footCfg.linearAccelerationErrorGain_z;
  config.Aa(3, 3) = footCfg.angularAccelerationErrorGain;
  config.Aa(4, 4) = footCfg.angularAccelerationErrorGain;

  return std::unique_ptr<StateInputConstraint>(
      new ZeroAccelerationConstraintCppAd(*referenceManagerPtr_, eeDynamics, contactPointIndex, config));
}

std::unique_ptr<StateInputConstraint> WBMpcSlidingContactInterface::getLockedStanceFootConstraint(
    const EndEffectorDynamics<scalar_t>& eeDynamics,
    size_t contactPointIndex) const {
  const ModelSettings::FootConstraintConfig& footCfg = modelSettings_.footConstraintConfig;

  EndEffectorDynamicsAccelerationsConstraint::Config config;
  config.b.setZero(6);
  config.Ax.setZero(6, 6);
  config.Av.setIdentity(6, 6);
  config.Aa.setIdentity(6, 6);

  if (!numerics::almost_eq(footCfg.positionErrorGain_z, 0.0)) {
    config.Ax(2, 2) = footCfg.positionErrorGain_z;
  }
  if (!numerics::almost_eq(footCfg.orientationErrorGain, 0.0)) {
    config.Ax.block(3, 3, 3, 3) = Eigen::MatrixXd::Identity(3, 3) * footCfg.orientationErrorGain;
  }

  config.Av.block(0, 0, 2, 2) = Eigen::MatrixXd::Identity(2, 2) * footCfg.linearVelocityErrorGain_xy;
  config.Av(2, 2) = footCfg.linearVelocityErrorGain_z;
  config.Av.block(3, 3, 3, 3) = Eigen::MatrixXd::Identity(3, 3) * footCfg.angularVelocityErrorGain;
  config.Aa.block(0, 0, 2, 2) = Eigen::MatrixXd::Identity(2, 2) * footCfg.linearAccelerationErrorGain_xy;
  config.Aa(2, 2) = footCfg.linearAccelerationErrorGain_z;
  config.Aa.block(3, 3, 3, 3) = Eigen::MatrixXd::Identity(3, 3) * footCfg.angularAccelerationErrorGain;

  return std::unique_ptr<StateInputConstraint>(
      new ZeroAccelerationConstraintCppAd(*referenceManagerPtr_, eeDynamics, contactPointIndex, config));
}

// ============================================================================
// Existing Constraint Helpers
// ============================================================================

std::unique_ptr<StateInputConstraint> WBMpcSlidingContactInterface::getNormalVelocityConstraint(
    const EndEffectorDynamics<scalar_t>& eeDynamics,
    size_t contactPointIndex) const {
  return std::unique_ptr<StateInputConstraint>(new SwingLegVerticalConstraintCppAd(*referenceManagerPtr_, eeDynamics, contactPointIndex));
}

std::unique_ptr<StateInputConstraint> WBMpcSlidingContactInterface::getJointMimicConstraint(size_t mimicIndex) const {
  boost::property_tree::ptree pt;
  boost::property_tree::read_info(taskFile_, pt);

  std::string prefix;
  if (mimicIndex == 0) {
    prefix = "mimicJoints.left_knee.";
  } else if (mimicIndex == 1) {
    prefix = "mimicJoints.right_knee.";
  } else {
    throw std::runtime_error("No mimic joint for index: " + std::to_string(mimicIndex));
  }

  std::string parentJointName;
  std::string childJointName;
  scalar_t multiplier = 1.0;
  scalar_t positionGain = 0.0;
  scalar_t velocityGain = 0.0;

  loadData::loadPtreeValue(pt, parentJointName, prefix + "parentJointName", verbose_);
  loadData::loadPtreeValue(pt, childJointName, prefix + "childJointName", verbose_);
  loadData::loadPtreeValue(pt, multiplier, prefix + "multiplier", verbose_);
  loadData::loadPtreeValue(pt, positionGain, prefix + "positionGain", verbose_);
  loadData::loadPtreeValue(pt, velocityGain, prefix + "velocityGain", verbose_);

  const JointMimicDynamicsConstraint::Config config(*mpcRobotModelPtr_, parentJointName, childJointName, multiplier, positionGain,
                                                    velocityGain);
  return std::unique_ptr<StateInputConstraint>(new JointMimicDynamicsConstraint(*mpcRobotModelPtr_, config));
}

std::unique_ptr<StateInputCost> WBMpcSlidingContactInterface::getJointTorqueCost(const std::string& taskFile) const {
  vector_t jointTorqueWeights(mpcRobotModelPtr_->getJointDim());
  loadData::loadEigenMatrix(taskFile, "joint_torque_weights", jointTorqueWeights);
  return std::unique_ptr<StateInputCost>(
      new JointTorqueCostCppAd(jointTorqueWeights, *pinocchioInterfacePtr_, *mpcRobotModelADPtr_, "jointTorqueCost", modelSettings_));
}

WBMpcSlidingWheelInterface::WBMpcSlidingWheelInterface(const std::string& taskFile,
                                                       const std::string& urdfFile,
                                                       const std::string& referenceFile,
                                                       bool setupOCP)
    : WBMpcSlidingContactInterface(taskFile, urdfFile, referenceFile, setupOCP, InputMode::SlidingWheel) {}

vector2_t WBMpcSlidingWheelInterface::getContactPlanarAcceleration(const vector_t& input, size_t contactIndex) const {
  return getSlidingWheelMpcRobotModel().getContactPlanarAcceleration(input, contactIndex);
}

vector6_t WBMpcSlidingWheelInterface::getReconstructedContactWrench(const vector_t& state,
                                                                    const vector_t& input,
                                                                    size_t contactIndex) {
  if (contactIndex >= N_CONTACTS) {
    throw std::out_of_range("contactIndex is out of range");
  }
  const std::array<vector6_t, N_CONTACTS> wrenches =
      reconstructSlidingWheelContactWrenches(state, input, getPinocchioInterface(), getSlidingWheelMpcRobotModel());
  return wrenches[contactIndex];
}

const WBSlidingWheelMpcRobotModel& WBMpcSlidingWheelInterface::getSlidingWheelMpcRobotModel() const {
  const auto* model = dynamic_cast<const WBSlidingWheelMpcRobotModel*>(&getMpcRobotModel());
  if (model == nullptr) {
    throw std::logic_error("WBMpcSlidingWheelInterface is not backed by WBSlidingWheelMpcRobotModel");
  }
  return *model;
}

WBSlidingWheelMpcRobotModel& WBMpcSlidingWheelInterface::getSlidingWheelMpcRobotModel() {
  auto* slidingModel = dynamic_cast<WBSlidingWheelMpcRobotModel*>(&getMpcRobotModel());
  if (slidingModel == nullptr) {
    throw std::logic_error("WBMpcSlidingWheelInterface is not backed by WBSlidingWheelMpcRobotModel");
  }
  return *slidingModel;
}

const WBSlidingWheelMpcRobotModelAD& WBMpcSlidingWheelInterface::getSlidingWheelMpcRobotModelAD() const {
  const auto* model = dynamic_cast<const WBSlidingWheelMpcRobotModelAD*>(&getMpcRobotModelAD());
  if (model == nullptr) {
    throw std::logic_error("WBMpcSlidingWheelInterface is not backed by WBSlidingWheelMpcRobotModelAD");
  }
  return *model;
}

}  // namespace ocs2::humanoid
