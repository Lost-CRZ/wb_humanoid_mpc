#include "humanoid_wb_mpc/dynamics/WBSlidingWheelDynamicsAD.h"

#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>

#include "humanoid_common_mpc/pinocchio_model/DynamicsHelperFunctions.h"

namespace ocs2::humanoid {

namespace {

template <typename SCALAR_T>
VECTOR6_T<SCALAR_T> verticalMomentWrench(const VECTOR_T<SCALAR_T>& input,
                                         WBSlidingWheelMpcRobotModelTpl<SCALAR_T>& mpcRobotModel,
                                         size_t contactIndex) {
  VECTOR6_T<SCALAR_T> wrench = VECTOR6_T<SCALAR_T>::Zero();
  wrench(2) = mpcRobotModel.getContactVerticalForce(input, contactIndex);
  wrench.tail(3) = mpcRobotModel.getContactMoment(input, contactIndex);
  return wrench;
}

template <typename SCALAR_T>
struct SlidingWheelKktSolution {
  VECTOR6_T<SCALAR_T> baseAcceleration = VECTOR6_T<SCALAR_T>::Zero();
  std::array<VECTOR6_T<SCALAR_T>, N_CONTACTS> contactWrenches;
};

template <typename SCALAR_T>
MATRIX_T<SCALAR_T> solveLinearSystemNoPivot(MATRIX_T<SCALAR_T> matrix, MATRIX_T<SCALAR_T> rhs) {
  const Eigen::Index dimension = matrix.rows();
  MATRIX_T<SCALAR_T> solution(dimension, rhs.cols());
  for (Eigen::Index pivotIndex = 0; pivotIndex < dimension - 1; ++pivotIndex) {
    const SCALAR_T pivot = matrix(pivotIndex, pivotIndex);
    for (Eigen::Index row = pivotIndex + 1; row < dimension; ++row) {
      const SCALAR_T factor = matrix(row, pivotIndex) / pivot;
      matrix.block(row, pivotIndex, 1, dimension - pivotIndex) -=
          factor * matrix.block(pivotIndex, pivotIndex, 1, dimension - pivotIndex);
      for (Eigen::Index rhsCol = 0; rhsCol < rhs.cols(); ++rhsCol) {
        rhs(row, rhsCol) -= factor * rhs(pivotIndex, rhsCol);
      }
    }
  }

  for (Eigen::Index row = dimension - 1; row >= 0; --row) {
    for (Eigen::Index rhsCol = 0; rhsCol < rhs.cols(); ++rhsCol) {
      SCALAR_T remaining = rhs(row, rhsCol);
      for (Eigen::Index col = row + 1; col < dimension; ++col) {
        remaining -= matrix(row, col) * solution(col, rhsCol);
      }
      solution(row, rhsCol) = remaining / matrix(row, row);
    }
  }
  return solution;
}

template <typename SCALAR_T>
VECTOR_T<SCALAR_T> solveLinearSystemNoPivot(MATRIX_T<SCALAR_T> matrix, const VECTOR_T<SCALAR_T>& rhs) {
  MATRIX_T<SCALAR_T> rhsMatrix(rhs.rows(), 1);
  rhsMatrix.col(0) = rhs;
  const MATRIX_T<SCALAR_T> solution = solveLinearSystemNoPivot(matrix, rhsMatrix);
  return solution.col(0);
}

template <typename SCALAR_T>
void fillSlidingWheelDynamicsTerms(const VECTOR_T<SCALAR_T>& state,
                                   const VECTOR_T<SCALAR_T>& input,
                                   const PinocchioInterfaceTpl<SCALAR_T>& pinInterface,
                                   WBSlidingWheelMpcRobotModelTpl<SCALAR_T>& mpcRobotModel,
                                   MATRIX_T<SCALAR_T>& massMatrix,
                                   VECTOR_T<SCALAR_T>& nle,
                                   MATRIX_T<SCALAR_T>& jxy,
                                   MATRIX_T<SCALAR_T>& jxyDot,
                                   VECTOR_T<SCALAR_T>& verticalMomentBaseForces) {
  const auto& model = pinInterface.getModel();
  auto data = pinInterface.getData();
  const VECTOR_T<SCALAR_T> q = mpcRobotModel.getGeneralizedCoordinates(state);
  const VECTOR_T<SCALAR_T> qd = mpcRobotModel.getGeneralizedVelocities(state, input);

  pinocchio::crba(model, data, q);
  data.M.template triangularView<Eigen::StrictlyLower>() = data.M.transpose().template triangularView<Eigen::StrictlyLower>();
  pinocchio::nonLinearEffects(model, data, q, qd);
  pinocchio::computeJointJacobiansTimeVariation(model, data, q, qd);

  massMatrix = data.M;
  nle = data.nle;
  jxy.setZero(2 * N_CONTACTS, mpcRobotModel.getGenCoordinatesDim());
  jxyDot.setZero(2 * N_CONTACTS, mpcRobotModel.getGenCoordinatesDim());
  verticalMomentBaseForces.setZero(6);

  for (size_t contactIndex = 0; contactIndex < N_CONTACTS; ++contactIndex) {
    const pinocchio::FrameIndex frameId =
        model.getFrameId(mpcRobotModel.modelSettings.contactNames[contactIndex]);
    MATRIX_T<SCALAR_T> frameJacobian = MATRIX_T<SCALAR_T>::Zero(6, mpcRobotModel.getGenCoordinatesDim());
    MATRIX_T<SCALAR_T> frameJacobianDot = MATRIX_T<SCALAR_T>::Zero(6, mpcRobotModel.getGenCoordinatesDim());
    pinocchio::computeFrameJacobian(model, data, q, frameId, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, frameJacobian);
    pinocchio::getFrameJacobianTimeVariation(model, data, frameId, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, frameJacobianDot);

    jxy.block(2 * contactIndex, 0, 2, mpcRobotModel.getGenCoordinatesDim()) = frameJacobian.block(0, 0, 2, mpcRobotModel.getGenCoordinatesDim());
    jxyDot.block(2 * contactIndex, 0, 2, mpcRobotModel.getGenCoordinatesDim()) =
        frameJacobianDot.block(0, 0, 2, mpcRobotModel.getGenCoordinatesDim());
    verticalMomentBaseForces.noalias() +=
        frameJacobian.block(0, 0, 6, 6).transpose() * verticalMomentWrench(input, mpcRobotModel, contactIndex);
  }
}

template <typename SCALAR_T>
SlidingWheelKktSolution<SCALAR_T> solveSlidingWheelKkt(
    const VECTOR_T<SCALAR_T>& state,
    const VECTOR_T<SCALAR_T>& input,
    const PinocchioInterfaceTpl<SCALAR_T>& pinInterface,
    WBSlidingWheelMpcRobotModelTpl<SCALAR_T>& mpcRobotModel) {
  MATRIX_T<SCALAR_T> massMatrix;
  VECTOR_T<SCALAR_T> nle;
  MATRIX_T<SCALAR_T> jxy;
  MATRIX_T<SCALAR_T> jxyDot;
  VECTOR_T<SCALAR_T> verticalMomentBaseForces;
  fillSlidingWheelDynamicsTerms(state, input, pinInterface, mpcRobotModel, massMatrix, nle, jxy, jxyDot, verticalMomentBaseForces);

  const VECTOR_T<SCALAR_T> qd = mpcRobotModel.getGeneralizedVelocities(state, input);
  const VECTOR_T<SCALAR_T> qddJoints = mpcRobotModel.getJointAccelerations(input);
  const MATRIX_T<SCALAR_T> massBaseBase = massMatrix.block(0, 0, 6, 6);
  const MATRIX_T<SCALAR_T> massBaseJoints = massMatrix.block(0, 6, 6, mpcRobotModel.getJointDim());
  const MATRIX_T<SCALAR_T> jxyBase = jxy.block(0, 0, 2 * N_CONTACTS, 6);
  const MATRIX_T<SCALAR_T> jxyJoints = jxy.block(0, 6, 2 * N_CONTACTS, mpcRobotModel.getJointDim());

  VECTOR_T<SCALAR_T> rhsDynamics = verticalMomentBaseForces - nle.head(6) - massBaseJoints * qddJoints;
  VECTOR_T<SCALAR_T> rhsAcceleration(2 * N_CONTACTS);
  for (size_t contactIndex = 0; contactIndex < N_CONTACTS; ++contactIndex) {
    rhsAcceleration.segment(2 * contactIndex, 2) = mpcRobotModel.getContactPlanarAcceleration(input, contactIndex);
  }
  rhsAcceleration.noalias() -= jxyJoints * qddJoints + jxyDot * qd;

  // Eliminate base acceleration through M_bb before solving for lambda_xy.
  // This keeps the generated CppAD model branch-free without no-pivot
  // elimination on the indefinite KKT matrix, whose lower-right block is zero.
  const MATRIX_T<SCALAR_T> jxyBaseTranspose = jxyBase.transpose();
  const MATRIX_T<SCALAR_T> invMassJxyTranspose = solveLinearSystemNoPivot(massBaseBase, jxyBaseTranspose);
  const VECTOR_T<SCALAR_T> invMassRhsDynamics = solveLinearSystemNoPivot(massBaseBase, rhsDynamics);

  const MATRIX_T<SCALAR_T> schur = jxyBase * invMassJxyTranspose;
  const VECTOR_T<SCALAR_T> schurRhs = rhsAcceleration - jxyBase * invMassRhsDynamics;

  MATRIX_T<SCALAR_T> dampedNormalMatrix = schur * schur;
  const SCALAR_T schurRegularization = SCALAR_T(1.0e-4);
  for (Eigen::Index index = 0; index < dampedNormalMatrix.rows(); ++index) {
    dampedNormalMatrix(index, index) += schurRegularization;
  }
  const VECTOR_T<SCALAR_T> dampedRhs = schur * schurRhs;
  const VECTOR_T<SCALAR_T> lambda = solveLinearSystemNoPivot(dampedNormalMatrix, dampedRhs);
  const VECTOR_T<SCALAR_T> baseAcceleration = invMassRhsDynamics + invMassJxyTranspose * lambda;

  // lambda_xy follows the MPC contact convention: force applied on the upper robot.

  SlidingWheelKktSolution<SCALAR_T> output;
  output.baseAcceleration = baseAcceleration;
  for (size_t contactIndex = 0; contactIndex < N_CONTACTS; ++contactIndex) {
    output.contactWrenches[contactIndex] = verticalMomentWrench(input, mpcRobotModel, contactIndex);
    output.contactWrenches[contactIndex].template head<2>() = lambda.segment(2 * contactIndex, 2);
  }
  return output;
}

}  // namespace

WBSlidingWheelDynamicsAD::WBSlidingWheelDynamicsAD(const PinocchioInterface& pinocchioInterface,
                                                   WBSlidingWheelMpcRobotModelAD& mpcRobotModel,
                                                   const std::string& modelName,
                                                   const ModelSettings& modelSettings)
    : SystemDynamicsBaseAD(), pinInterfaceCppAd_(pinocchioInterface.toCppAd()), mpcRobotModel_(mpcRobotModel) {
  initialize(mpcRobotModel_.getStateDim(), mpcRobotModel_.getInputDim(), modelName, modelSettings.modelFolderCppAd,
             modelSettings.recompileLibrariesCppAd, modelSettings.verboseCppAd);
}

ad_vector_t WBSlidingWheelDynamicsAD::systemFlowMap(ad_scalar_t time,
                                                    const ad_vector_t& state,
                                                    const ad_vector_t& input,
                                                    const ad_vector_t& parameters) const {
  (void)time;
  (void)parameters;
  return computeSlidingWheelStateDerivative<ad_scalar_t>(state, input, pinInterfaceCppAd_, mpcRobotModel_);
}

template <typename SCALAR_T>
std::array<VECTOR6_T<SCALAR_T>, N_CONTACTS> reconstructSlidingWheelContactWrenches(
    const VECTOR_T<SCALAR_T>& state,
    const VECTOR_T<SCALAR_T>& input,
    const PinocchioInterfaceTpl<SCALAR_T>& pinInterface,
    WBSlidingWheelMpcRobotModelTpl<SCALAR_T>& mpcRobotModel) {
  return solveSlidingWheelKkt(state, input, pinInterface, mpcRobotModel).contactWrenches;
}

template <typename SCALAR_T>
VECTOR6_T<SCALAR_T> computeSlidingWheelBaseAcceleration(
    const VECTOR_T<SCALAR_T>& state,
    const VECTOR_T<SCALAR_T>& input,
    const PinocchioInterfaceTpl<SCALAR_T>& pinInterface,
    WBSlidingWheelMpcRobotModelTpl<SCALAR_T>& mpcRobotModel) {
  return solveSlidingWheelKkt(state, input, pinInterface, mpcRobotModel).baseAcceleration;
}

template <typename SCALAR_T>
VECTOR_T<SCALAR_T> computeSlidingWheelGeneralizedAccelerations(
    const VECTOR_T<SCALAR_T>& state,
    const VECTOR_T<SCALAR_T>& input,
    const PinocchioInterfaceTpl<SCALAR_T>& pinInterface,
    WBSlidingWheelMpcRobotModelTpl<SCALAR_T>& mpcRobotModel) {
  VECTOR_T<SCALAR_T> generalizedAccelerations = VECTOR_T<SCALAR_T>::Zero(mpcRobotModel.getGenCoordinatesDim());
  generalizedAccelerations.head(6) = computeSlidingWheelBaseAcceleration(state, input, pinInterface, mpcRobotModel);
  generalizedAccelerations.tail(mpcRobotModel.getJointDim()) = mpcRobotModel.getJointAccelerations(input);
  return generalizedAccelerations;
}

template <typename SCALAR_T>
VECTOR_T<SCALAR_T> computeSlidingWheelStateDerivative(
    const VECTOR_T<SCALAR_T>& state,
    const VECTOR_T<SCALAR_T>& input,
    const PinocchioInterfaceTpl<SCALAR_T>& pinInterface,
    WBSlidingWheelMpcRobotModelTpl<SCALAR_T>& mpcRobotModel) {
  VECTOR_T<SCALAR_T> stateDerivative = VECTOR_T<SCALAR_T>::Zero(mpcRobotModel.getStateDim());
  stateDerivative.head(3) = state.segment(mpcRobotModel.getGenCoordinatesDim(), 3);
  stateDerivative.segment(3, 3) = state.segment(mpcRobotModel.getGenCoordinatesDim() + 3, 3);
  stateDerivative.segment(6, mpcRobotModel.getJointDim()) = mpcRobotModel.getJointVelocities(state, input);
  stateDerivative.tail(mpcRobotModel.getGenCoordinatesDim()) =
      computeSlidingWheelGeneralizedAccelerations(state, input, pinInterface, mpcRobotModel);
  return stateDerivative;
}

template <typename SCALAR_T>
VECTOR_T<SCALAR_T> computeSlidingWheelJointTorques(
    const VECTOR_T<SCALAR_T>& state,
    const VECTOR_T<SCALAR_T>& input,
    PinocchioInterfaceTpl<SCALAR_T>& pinInterface,
    WBSlidingWheelMpcRobotModelTpl<SCALAR_T>& mpcRobotModel) {
  const VECTOR_T<SCALAR_T> q = mpcRobotModel.getGeneralizedCoordinates(state);
  const VECTOR_T<SCALAR_T> qd = mpcRobotModel.getGeneralizedVelocities(state, input);
  const VECTOR_T<SCALAR_T> qddJoints = mpcRobotModel.getJointAccelerations(input);
  const std::array<VECTOR6_T<SCALAR_T>, N_CONTACTS> footWrenches =
      reconstructSlidingWheelContactWrenches(state, input, pinInterface, mpcRobotModel);
  return computeJointTorques<SCALAR_T>(q, qd, qddJoints, footWrenches, pinInterface);
}

template std::array<vector6_t, N_CONTACTS> reconstructSlidingWheelContactWrenches(
    const vector_t& state,
    const vector_t& input,
    const PinocchioInterfaceTpl<scalar_t>& pinInterface,
    WBSlidingWheelMpcRobotModelTpl<scalar_t>& mpcRobotModel);
template std::array<ad_vector6_t, N_CONTACTS> reconstructSlidingWheelContactWrenches(
    const ad_vector_t& state,
    const ad_vector_t& input,
    const PinocchioInterfaceTpl<ad_scalar_t>& pinInterface,
    WBSlidingWheelMpcRobotModelTpl<ad_scalar_t>& mpcRobotModel);

template vector6_t computeSlidingWheelBaseAcceleration(const vector_t& state,
                                                       const vector_t& input,
                                                       const PinocchioInterfaceTpl<scalar_t>& pinInterface,
                                                       WBSlidingWheelMpcRobotModelTpl<scalar_t>& mpcRobotModel);
template ad_vector6_t computeSlidingWheelBaseAcceleration(const ad_vector_t& state,
                                                          const ad_vector_t& input,
                                                          const PinocchioInterfaceTpl<ad_scalar_t>& pinInterface,
                                                          WBSlidingWheelMpcRobotModelTpl<ad_scalar_t>& mpcRobotModel);

template vector_t computeSlidingWheelGeneralizedAccelerations(const vector_t& state,
                                                              const vector_t& input,
                                                              const PinocchioInterfaceTpl<scalar_t>& pinInterface,
                                                              WBSlidingWheelMpcRobotModelTpl<scalar_t>& mpcRobotModel);
template ad_vector_t computeSlidingWheelGeneralizedAccelerations(const ad_vector_t& state,
                                                                 const ad_vector_t& input,
                                                                 const PinocchioInterfaceTpl<ad_scalar_t>& pinInterface,
                                                                 WBSlidingWheelMpcRobotModelTpl<ad_scalar_t>& mpcRobotModel);

template vector_t computeSlidingWheelStateDerivative(const vector_t& state,
                                                     const vector_t& input,
                                                     const PinocchioInterfaceTpl<scalar_t>& pinInterface,
                                                     WBSlidingWheelMpcRobotModelTpl<scalar_t>& mpcRobotModel);
template ad_vector_t computeSlidingWheelStateDerivative(const ad_vector_t& state,
                                                        const ad_vector_t& input,
                                                        const PinocchioInterfaceTpl<ad_scalar_t>& pinInterface,
                                                        WBSlidingWheelMpcRobotModelTpl<ad_scalar_t>& mpcRobotModel);

template vector_t computeSlidingWheelJointTorques(const vector_t& state,
                                                  const vector_t& input,
                                                  PinocchioInterfaceTpl<scalar_t>& pinInterface,
                                                  WBSlidingWheelMpcRobotModelTpl<scalar_t>& mpcRobotModel);
template ad_vector_t computeSlidingWheelJointTorques(const ad_vector_t& state,
                                                     const ad_vector_t& input,
                                                     PinocchioInterfaceTpl<ad_scalar_t>& pinInterface,
                                                     WBSlidingWheelMpcRobotModelTpl<ad_scalar_t>& mpcRobotModel);

}  // namespace ocs2::humanoid
