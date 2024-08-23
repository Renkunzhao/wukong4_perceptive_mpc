#pragma once

#include <vector>
#include <functional>
#include <Eigen/Dense>

namespace StateEstimate{

using namespace std;
using namespace Eigen;
using KinematicsFunc = function<pair<vector<Vector3d>, vector<Vector3d>>(const VectorXd& rbdState)>;

/**
 * StateEstimateBase
 *
 * @param[in] jointPos
 * @param[in] jointVel 
 * @param[in] quat 
 * @param[in] angularVelLocal
 * @param[in] linearAccelLocal
 * @param[out] rbdstate [baseZyxeuler, basePos, jointPos, baseAngularVelGlobal, baseLinearVelGlobal, jointVel]
 *
 */
class StateEstimateBase {
 public:
  /**
  * constructor
  *
  * @param[in] eePosFunc function to calculate eepos in Body-World Alignment frame
  * which has origin coincided with the origin of the body, and orientation aligned with world frame
  * @param[in] eeVelFunc same as above
  * @param[in] jointNum num of joints
  * @param[in] numContacts num of legs
  * 
  */
  StateEstimateBase(KinematicsFunc eeKinematicsFunc, size_t numJoint, size_t numContacts);
  virtual void updateJointStates(const VectorXd& jointPos, const VectorXd& jointVel);
  virtual void updateContact(vector<bool> contactFlag) { assert(contactFlag.size()==numContacts_); contactFlag_ = contactFlag; }
  virtual void updateImu(const Quaternion<double>& quat, const Vector3d& angularVelLocal, const Vector3d& linearAccelLocal);

  virtual VectorXd update() = 0;

 protected:
  void updateAngular(const Vector3d& zyx, const VectorXd& angularVel);
  void updateLinear(const VectorXd& pos, const VectorXd& linearVel);

  Vector3d zyxOffset_ = Vector3d::Zero();
  VectorXd rbdState_;
  vector<bool> contactFlag_;
  Quaternion<double> quat_;
  Vector3d angularVelLocal_, linearAccelLocal_;

  size_t numContacts_, actuatedDofNum_, generalizedCoordinatesNum_;
  KinematicsFunc eeKinematicsFunc_;
};

} // namespace StateEstimate
