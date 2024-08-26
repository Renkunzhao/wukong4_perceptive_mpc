#include "wukong4_estimation/StateEstimateBase.h"

#include <ocs2_robotic_tools/common/RotationTransforms.h>
#include <ocs2_robotic_tools/common/RotationDerivativesTransforms.h>

namespace StateEstimate{

StateEstimateBase::StateEstimateBase(KinematicsFunc eeKinematicsFunc, size_t numJoint, size_t numContacts)
  : eeKinematicsFunc_(eeKinematicsFunc), numContacts_(numContacts), actuatedDofNum_(numJoint),
    contactFlag_(numContacts, false){
    generalizedCoordinatesNum_ = 6 + actuatedDofNum_;
    rbdState_ = VectorXd::Zero(2*generalizedCoordinatesNum_);
}

void StateEstimateBase::updateJointStates(const VectorXd& jointPos, const VectorXd& jointVel) {
  rbdState_.segment(6, actuatedDofNum_) = jointPos;
  rbdState_.segment(6 + generalizedCoordinatesNum_, actuatedDofNum_) = jointVel;
}

void StateEstimateBase::updateImu(const Eigen::Quaternion<double>& quat, const Vector3d& angularVelLocal,
                                  const Vector3d& linearAccelLocal) {
  quat_ = quat;
  angularVelLocal_ = angularVelLocal;
  linearAccelLocal_ = linearAccelLocal;

  Vector3d zyx = quat.toRotationMatrix().eulerAngles(2, 1, 0);
  ocs2::makeEulerAnglesUnique(zyx);
  const auto yaw = ocs2::moduloAngleWithReference(zyx[0], zyxOffset_[0]);
  // zyxOffset_ << yaw, zyx[1], zyx[2];
  zyxOffset_ << 0, zyx[1], zyx[2];
  Vector3d angularVelGlobal = ocs2::getGlobalAngularVelocityFromEulerAnglesZyxDerivatives<double>(
      zyxOffset_, ocs2::getEulerAnglesZyxDerivativesFromLocalAngularVelocity<double>(zyxOffset_, angularVelLocal));
  updateAngular(zyxOffset_, angularVelGlobal);
}

void StateEstimateBase::updateAngular(const Vector3d& zyx, const VectorXd& angularVel) {
  rbdState_.segment<3>(0) = zyx;
  rbdState_.segment<3>(generalizedCoordinatesNum_) = angularVel;
}

void StateEstimateBase::updateLinear(const VectorXd& pos, const VectorXd& linearVel) {
  rbdState_.segment<3>(3) = pos;
  rbdState_.segment<3>(generalizedCoordinatesNum_ + 3) = linearVel;
}

} // namespace StateEstimate