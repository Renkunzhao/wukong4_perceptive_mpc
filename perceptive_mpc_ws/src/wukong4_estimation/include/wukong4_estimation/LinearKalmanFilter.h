#pragma once

#include "wukong4_estimation/StateEstimateBase.h"

namespace StateEstimate{

/**
 * This class implements a state estimator based on LKF, integrating IMU and leg kinematics information.
 * @ref https://zhuanlan.zhihu.com/p/354034309
 * @ref code https://github.com/qiayuanl/legged_control/tree/master/legged_estimation
 *
 */
class LinearKalmanFilter : public StateEstimateBase {
 public:
  LinearKalmanFilter(KinematicsFunc eeKinematicsFunc, size_t numJoint, size_t numContacts);

  VectorXd update() override;

  void loadSettings(const std::string& taskFile, bool verbose);

 protected:
  /**
  * feetHeights_ are all set zero by default
  * This function should update the real height for each feet 
  */
  virtual void updateFeetHeights() {};
  VectorXd feetHeights_;

  // Config
  double dt_ = 0.001;
  double footRadius_ = 0.0;
  double imuProcessNoisePosition_ = 0.02;
  double imuProcessNoiseVelocity_ = 0.02;
  double footProcessNoisePosition_ = 0.002;
  double footSensorNoisePosition_ = 0.005;
  double footSensorNoiseVelocity_ = 0.1;
  double footHeightSensorNoise_ = 0.01;

 private:
  size_t dimContacts_, numState_, numObserve_;

  MatrixXd a_, b_, c_, q_, p_, r_;
  VectorXd xHat_, ps_, vs_;
};

} // namespace StateEstimate
