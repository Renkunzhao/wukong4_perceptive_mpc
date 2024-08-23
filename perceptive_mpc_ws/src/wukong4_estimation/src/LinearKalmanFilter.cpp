#include "wukong4_estimation/LinearKalmanFilter.h"

#include <ocs2_core/misc/LoadData.h>
#include <ocs2_robotic_tools/common/RotationTransforms.h>
#include <ocs2_robotic_tools/common/RotationDerivativesTransforms.h>

namespace StateEstimate{

LinearKalmanFilter::LinearKalmanFilter(KinematicsFunc eeKinematicsFunc, size_t numJoint, size_t numContacts)
    : StateEstimateBase(eeKinematicsFunc, numJoint, numContacts),
      dimContacts_(3 * numContacts_),
      numState_(6 + dimContacts_),
      numObserve_(2 * dimContacts_ + numContacts_) {
  xHat_.setZero(numState_);
  ps_.setZero(dimContacts_);
  vs_.setZero(dimContacts_);
  a_.setIdentity(numState_, numState_);
  b_.setZero(numState_, 3);
  MatrixXd c1(3, 6), c2(3, 6);
  c1 << Matrix3d::Identity(), Matrix3d::Zero();
  c2 << Matrix3d::Zero(), Matrix3d::Identity();
  c_.setZero(numObserve_, numState_);
  for (ssize_t i = 0; i < numContacts_; ++i) {
    c_.block(3 * i, 0, 3, 6) = c1;
    c_.block(3 * (numContacts_ + i), 0, 3, 6) = c2;
    c_(2 * dimContacts_ + i, 6 + 3 * i + 2) = 1.0;
  }
  c_.block(0, 6, dimContacts_, dimContacts_) = -MatrixXd::Identity(dimContacts_, dimContacts_);

  q_.setIdentity(numState_, numState_);
  p_.setIdentity(numState_, numState_);
  p_ = 100. * p_;
  r_.setIdentity(numObserve_, numObserve_);
  
  feetHeights_.setZero(numContacts_);
}

VectorXd LinearKalmanFilter::update() {
  const auto [eePos, eeVel] = eeKinematicsFunc_(rbdState_);
  if(eePos.size() != numContacts_ || eeVel.size() != numContacts_){
    throw runtime_error("eePos or eeVel has wront size");
  }

  MatrixXd q = MatrixXd::Identity(numState_, numState_);
  q.block(0, 0, 3, 3) = q_.block(0, 0, 3, 3) * imuProcessNoisePosition_;
  q.block(3, 3, 3, 3) = q_.block(3, 3, 3, 3) * imuProcessNoiseVelocity_;
  q.block(6, 6, dimContacts_, dimContacts_) = q_.block(6, 6, dimContacts_, dimContacts_) * footProcessNoisePosition_;

  MatrixXd r = MatrixXd::Identity(numObserve_, numObserve_);
  r.block(0, 0, dimContacts_, dimContacts_) = r_.block(0, 0, dimContacts_, dimContacts_) * footSensorNoisePosition_;
  r.block(dimContacts_, dimContacts_, dimContacts_, dimContacts_) =
      r_.block(dimContacts_, dimContacts_, dimContacts_, dimContacts_) * footSensorNoiseVelocity_;
  r.block(2 * dimContacts_, 2 * dimContacts_, numContacts_, numContacts_) =
      r_.block(2 * dimContacts_, 2 * dimContacts_, numContacts_, numContacts_) * footHeightSensorNoise_;

  for (int i = 0; i < numContacts_; i++) {
    int i1 = 3 * i;

    int qIndex = 6 + i1;
    int rIndex1 = i1;
    int rIndex2 = dimContacts_ + i1;
    int rIndex3 = 2 * dimContacts_ + i;
    bool isContact = contactFlag_[i];

    double high_suspect_number(100);
    q.block(qIndex, qIndex, 3, 3) = (isContact ? 1. : high_suspect_number) * q.block(qIndex, qIndex, 3, 3);
    r.block(rIndex1, rIndex1, 3, 3) = (isContact ? 1. : high_suspect_number) * r.block(rIndex1, rIndex1, 3, 3);
    r.block(rIndex2, rIndex2, 3, 3) = (isContact ? 1. : high_suspect_number) * r.block(rIndex2, rIndex2, 3, 3);
    r(rIndex3, rIndex3) = (isContact ? 1. : high_suspect_number) * r(rIndex3, rIndex3);

    ps_.segment(3 * i, 3) = -eePos[i];
    ps_.segment(3 * i, 3)[2] += footRadius_;
    vs_.segment(3 * i, 3) = -eeVel[i];
  }

  Vector3d g(0, 0, -9.81);
  Vector3d accel = ocs2::getRotationMatrixFromZyxEulerAngles(quat_.toRotationMatrix().eulerAngles(2, 1, 0)) * linearAccelLocal_ + g;

  updateFeetHeights();

  VectorXd y(numObserve_);
  y << ps_, vs_, feetHeights_;
  xHat_ = a_ * xHat_ + b_ * accel;
  MatrixXd at = a_.transpose();
  MatrixXd pm = a_ * p_ * at + q;
  MatrixXd cT = c_.transpose();
  MatrixXd yModel = c_ * xHat_;
  MatrixXd ey = y - yModel;
  MatrixXd s = c_ * pm * cT + r;

  VectorXd sEy = s.lu().solve(ey);
  xHat_ += pm * cT * sEy;

  MatrixXd sC = s.lu().solve(c_);
  p_ = (MatrixXd::Identity(numState_, numState_) - pm * cT * sC) * pm;

  MatrixXd pt = p_.transpose();
  p_ = (p_ + pt) / 2.0;

  updateLinear(xHat_.segment<3>(0), xHat_.segment<3>(3));

  return rbdState_;
}

void LinearKalmanFilter::loadSettings(const std::string& taskFile, bool verbose) {
  boost::property_tree::ptree pt;
  boost::property_tree::read_info(taskFile, pt);
  std::string prefix = "kalmanFilter.";
  if (verbose) {
    std::cerr << "\n #### Kalman Filter Noise:";
    std::cerr << "\n #### =============================================================================\n";
  }

  ocs2::loadData::loadPtreeValue(pt, dt_, prefix + "dt", verbose);
  ocs2::loadData::loadPtreeValue(pt, footRadius_, prefix + "footRadius", verbose);
  ocs2::loadData::loadPtreeValue(pt, imuProcessNoisePosition_, prefix + "imuProcessNoisePosition", verbose);
  ocs2::loadData::loadPtreeValue(pt, imuProcessNoiseVelocity_, prefix + "imuProcessNoiseVelocity", verbose);
  ocs2::loadData::loadPtreeValue(pt, footProcessNoisePosition_, prefix + "footProcessNoisePosition", verbose);
  ocs2::loadData::loadPtreeValue(pt, footSensorNoisePosition_, prefix + "footSensorNoisePosition", verbose);
  ocs2::loadData::loadPtreeValue(pt, footSensorNoiseVelocity_, prefix + "footSensorNoiseVelocity", verbose);
  ocs2::loadData::loadPtreeValue(pt, footHeightSensorNoise_, prefix + "footHeightSensorNoise", verbose);

  a_.block(0, 3, 3, 3) = dt_ * Matrix3d::Identity();
  b_.block(0, 0, 3, 3) = 0.5 * dt_ * dt_ * Matrix3d::Identity();
  b_.block(3, 0, 3, 3) = dt_ * Matrix3d::Identity();
  q_.block(0, 0, 3, 3) = (dt_ / 20.f) * Matrix3d::Identity();
  q_.block(3, 3, 3, 3) = (dt_ * 9.81f / 20.f) * Matrix3d::Identity();
  q_.block(6, 6, dimContacts_, dimContacts_) = dt_ * MatrixXd::Identity(dimContacts_, dimContacts_);
}

} // namespace StateEstimate
