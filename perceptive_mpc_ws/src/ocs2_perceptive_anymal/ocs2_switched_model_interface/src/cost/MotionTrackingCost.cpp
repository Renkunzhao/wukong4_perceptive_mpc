//
// Created by rgrandia on 30.04.21.
//

#include "ocs2_switched_model_interface/cost/MotionTrackingCost.h"

#include <boost/property_tree/info_parser.hpp>
#include <boost/property_tree/ptree.hpp>

#include <ocs2_core/misc/LoadData.h>

#include "ocs2_switched_model_interface/core/Rotations.h"
#include "ocs2_switched_model_interface/core/SwitchedModelPrecomputation.h"
#include "ocs2_switched_model_interface/cost/CostElements.h"

namespace switched_model {

namespace {

template <typename SCALAR_T>
Eigen::Matrix<SCALAR_T, -1, 1> computeMotionTargets(const comkino_state_s_t<SCALAR_T>& x, const comkino_input_s_t<SCALAR_T>& u,
                                                    const KinematicsModelBase<SCALAR_T>& kinematics) {
  // Extract elements from reference
  const auto basePose = getBasePose(x);
  const auto base_baseTwist = getBaseLocalVelocities(x);
  const auto eulerAngles = getOrientation(basePose);
  const auto qJoints = getJointPositions(x);
  const auto dqJoints = getJointVelocities(u);

  CostElements<SCALAR_T> motionTarget;
  motionTarget.eulerXYZ = eulerAngles;
  motionTarget.comPosition = getPositionInOrigin(basePose);
  motionTarget.comAngularVelocity = rotateVectorBaseToOrigin(getAngularVelocity(base_baseTwist), eulerAngles);
  motionTarget.comLinearVelocity = rotateVectorBaseToOrigin(getLinearVelocity(base_baseTwist), eulerAngles);
  for (size_t leg = NUM_3Dof_CONTACT_POINTS; leg < NUM_CONTACT_POINTS; ++leg) {
    vector3_s_t<SCALAR_T> tmpEulerAngle;
    matrix3_s_t<SCALAR_T> footOriInOrigin;
    motionTarget.jointPosition[leg] = qJoints.template segment<6>(6 * leg);
    footOriInOrigin = kinematics.footOrientationInOriginFrame(leg, basePose, qJoints);
    tmpEulerAngle(2) = atan2(-footOriInOrigin(0,1),footOriInOrigin(0,0));
    tmpEulerAngle(1) = asin(footOriInOrigin(0,2));
    tmpEulerAngle(0) = atan2(-footOriInOrigin(1,2),footOriInOrigin(2,2));
    motionTarget.footPosition[leg].template head<3>() = tmpEulerAngle;
    motionTarget.footPosition[leg].template tail<3>() = kinematics.footPositionInOriginFrame(leg, basePose, qJoints);
    motionTarget.jointVelocity[leg] = dqJoints.template segment<6>(6 * leg);
    // motionTarget.footVelocity[leg].template head<3>() = kinematics.footAngularVelocityInOriginFrame(leg, basePose, base_baseTwist, qJoints, dqJoints);
    motionTarget.footVelocity[leg].template tail<3>() = kinematics.footVelocityInOriginFrame(leg, basePose, base_baseTwist, qJoints, dqJoints);
    motionTarget.contactForce[leg] = u.template segment<6>(6 * leg);
  }
  return motionTarget.asVector();
}

}  // namespace

MotionTrackingCost::MotionTrackingCost(const Weights& settings, const ad_kinematic_model_t& adKinematicModel,
                                       const ModelSettings& modelSettings)
    : adKinematicModelPtr_(adKinematicModel.clone()), modelSettings_(modelSettings) {
  // Weights are sqrt of settings
  CostElements<ocs2::scalar_t> weightStruct;
  weightStruct.eulerXYZ = settings.eulerXYZ.cwiseSqrt();
  weightStruct.comPosition = settings.comPosition.cwiseSqrt();
  weightStruct.comAngularVelocity = settings.comAngularVelocity.cwiseSqrt();
  weightStruct.comLinearVelocity = settings.comLinearVelocity.cwiseSqrt();
  for (size_t leg = NUM_3Dof_CONTACT_POINTS; leg < NUM_CONTACT_POINTS; ++leg) {
    weightStruct.jointPosition[leg] = settings.jointPosition[leg].cwiseSqrt();
    weightStruct.footPosition[leg] = settings.footPosition[leg].cwiseSqrt();
    weightStruct.jointVelocity[leg] = settings.jointVelocity[leg].cwiseSqrt();
    weightStruct.footVelocity[leg] = settings.footVelocity[leg].cwiseSqrt();
    weightStruct.contactForce[leg] = settings.contactForce[leg].cwiseSqrt();
  }
  sqrtWeights_ = weightStruct.asVector();

  initialize(STATE_DIM, INPUT_DIM, CostElements<ocs2::scalar_t>::Size() + sqrtWeights_.size(),
             modelSettings_.robotName_ + "_MotionTrackingCost", modelSettings_.autodiffLibraryFolder_, modelSettings_.recompileLibraries_);
};

ocs2::vector_t MotionTrackingCost::getParameters(ocs2::scalar_t time, const ocs2::TargetTrajectories& targetTrajectories,
                                                 const ocs2::PreComputation& preComputation) const {
  const auto& switchedModelPreComp = ocs2::cast<SwitchedModelPreComputation>(preComputation);

  ocs2::vector_t parameters(CostElements<ocs2::scalar_t>::Size() + sqrtWeights_.size());
  parameters << switchedModelPreComp.getMotionReference().asVector(), sqrtWeights_;
  return parameters;
}

MotionTrackingCost::MotionTrackingCost(const MotionTrackingCost& other)
    : ocs2::StateInputCostGaussNewtonAd(other),
      adKinematicModelPtr_(other.adKinematicModelPtr_->clone()),
      sqrtWeights_(other.sqrtWeights_),
      modelSettings_(other.modelSettings_) {}

ocs2::ad_vector_t MotionTrackingCost::costVectorFunction(ocs2::ad_scalar_t time, const ocs2::ad_vector_t& state,
                                                         const ocs2::ad_vector_t& input, const ocs2::ad_vector_t& parameters) const {
  auto referenceTargets = parameters.head(CostElements<ocs2::scalar_t>::Size());
  auto sqrtWeights = parameters.tail(sqrtWeights_.size());
  
  const auto currentTargets = computeMotionTargets<ocs2::ad_scalar_t>(state, input, *adKinematicModelPtr_);
  ocs2::ad_vector_t errors = (currentTargets - referenceTargets).cwiseProduct(sqrtWeights);

  // Rotation error, expressed in base frame
  auto rotationErrorInBase = rotationErrorInLocalEulerXYZ<ocs2::ad_scalar_t>(currentTargets.head<3>(), parameters.head<3>());
  
  // For the orientation, we replace the error in Euler angles coordinates with a proper rotation error.
  errors.head<3>() = rotationErrorInBase.cwiseProduct(sqrtWeights.head<3>());
  
  feet_array_t<vector3_ad_t> rotationErrorInFoot;
    for (size_t leg = NUM_3Dof_CONTACT_POINTS; leg < NUM_CONTACT_POINTS; ++leg) {
      size_t index = 12 + 6 + 30 * leg;
      rotationErrorInFoot[leg] = rotationErrorInWorldEulerXYZ<ocs2::ad_scalar_t>(currentTargets.segment<3>(index), parameters.segment<3>(index));
      errors.segment<3>(index) = rotationErrorInFoot[leg].cwiseProduct(sqrtWeights.segment<3>(index));
    }

  return errors;
}

MotionTrackingCost::Weights loadWeightsFromFile(const std::string& filename, const std::string& fieldname, bool verbose) {
  MotionTrackingCost::Weights weights;

  boost::property_tree::ptree pt;
  boost::property_tree::read_info(filename, pt);

  if (verbose) {
    std::cerr << "\n #### Tacking Cost Weights:" << std::endl;
    std::cerr << " #### ==================================================" << std::endl;
  }

  ocs2::loadData::loadPtreeValue(pt, weights.eulerXYZ.x(), fieldname + ".roll", verbose);
  ocs2::loadData::loadPtreeValue(pt, weights.eulerXYZ.y(), fieldname + ".pitch", verbose);
  ocs2::loadData::loadPtreeValue(pt, weights.eulerXYZ.z(), fieldname + ".yaw", verbose);
  ocs2::loadData::loadPtreeValue(pt, weights.comPosition.x(), fieldname + ".base_position_x", verbose);
  ocs2::loadData::loadPtreeValue(pt, weights.comPosition.y(), fieldname + ".base_position_y", verbose);
  ocs2::loadData::loadPtreeValue(pt, weights.comPosition.z(), fieldname + ".base_position_z", verbose);
  ocs2::loadData::loadPtreeValue(pt, weights.comAngularVelocity.x(), fieldname + ".base_angular_vel_x", verbose);
  ocs2::loadData::loadPtreeValue(pt, weights.comAngularVelocity.y(), fieldname + ".base_angular_vel_y", verbose);
  ocs2::loadData::loadPtreeValue(pt, weights.comAngularVelocity.z(), fieldname + ".base_angular_vel_z", verbose);
  ocs2::loadData::loadPtreeValue(pt, weights.comLinearVelocity.x(), fieldname + ".base_linear_vel_x", verbose);
  ocs2::loadData::loadPtreeValue(pt, weights.comLinearVelocity.y(), fieldname + ".base_linear_vel_y", verbose);
  ocs2::loadData::loadPtreeValue(pt, weights.comLinearVelocity.z(), fieldname + ".base_linear_vel_z", verbose);
  for (size_t leg = NUM_3Dof_CONTACT_POINTS; leg < NUM_CONTACT_POINTS; ++leg) {
    bool legVerbose = verbose && (leg == 0);
    std::vector<double> jointPosVec, jointVelVec, footPosVec, footVelVec, contactForceVec;

    ocs2::loadData::loadStdVector(filename, fieldname + ".joint_position", jointPosVec, legVerbose);
    if (!jointPosVec.empty()) {weights.jointPosition[leg] = Eigen::Map<vector_t>(jointPosVec.data(), jointPosVec.size());}

    ocs2::loadData::loadStdVector(filename, fieldname + ".joint_velocity", jointVelVec, legVerbose);
    if (!jointVelVec.empty()) {weights.jointVelocity[leg] = Eigen::Map<vector_t>(jointVelVec.data(), jointVelVec.size());}

    ocs2::loadData::loadStdVector(filename, fieldname + ".foot_position", footPosVec, legVerbose);
    if (!footPosVec.empty()) {weights.footPosition[leg] = Eigen::Map<vector_t>(footPosVec.data(), footPosVec.size());}

    ocs2::loadData::loadStdVector(filename, fieldname + ".foot_velocity", footVelVec, legVerbose);
    if (!footVelVec.empty()) {weights.footVelocity[leg] = Eigen::Map<vector_t>(footVelVec.data(), footVelVec.size());}

    ocs2::loadData::loadStdVector(filename, fieldname + ".contact_force", contactForceVec, legVerbose);
    if (!contactForceVec.empty()) {weights.contactForce[leg] = Eigen::Map<vector_t>(contactForceVec.data(), contactForceVec.size());}
  }

  if (verbose) {
    std::cerr << " #### ================================================ ####" << std::endl;
  }

  return weights;
}

}  // namespace switched_model
