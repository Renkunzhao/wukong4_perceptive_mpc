/*
 * MrtController.h
 *
 *  Created on: 2024-5-18
 *      Author: Ren kunzhao
 */
#pragma once

#include <pinocchio/fwd.hpp>  // this must be include first; otherwise boost-container-limits https://github.com/stack-of-tasks/pinocchio/issues/969

#include <memory>

// wukong4_hw
#include <StateMachineController.h>
#ifdef USE_SIM
    #include <RaisimManager.h>
#endif

// ros
#include <ros/init.h>
#include <ros/ros.h>
#include <ros/package.h>

#include <ocs2_core/misc/Benchmark.h>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_core/thread_support/ExecuteAndSleep.h>
#include <ocs2_core/thread_support/SetThreadPriority.h>

#include <ocs2_ros_interfaces/mrt/MRT_ROS_Interface.h>

#include <wukong4_estimation/PerceptiveState.h>

#include <wukong4_wbc/TSID_WBC.h>

#include "CentroidalModelMrtInterface.h"

namespace CentroidalModel {
using namespace ocs2;

class ContactStateFilter {
public:
    ContactStateFilter(size_t filterSize)
        : filterSize_(filterSize) {}

    void update(const std::vector<bool>& newState) {
        // 添加新的状态到缓存
        stateCache_.push_back(newState);
        if (stateCache_.size() > filterSize_) {
            stateCache_.pop_front(); // 保持缓存大小不超过 filterSize_
        }

        // 检查缓存中的值是否稳定
        if (isStable()) {
            contactState_ = stateCache_.back();
        }
    }

    const std::vector<bool>& getContactState() const {
        return contactState_;
    }

private:
    bool isStable() const {
        // 检查缓存中的所有元素是否相同
        for (size_t i = 1; i < stateCache_.size(); ++i) {
            if (stateCache_[i] != stateCache_[0]) {
                return false;
            }
        }
        return true;
    }

    size_t filterSize_;
    std::deque<std::vector<bool>> stateCache_;
    std::vector<bool> contactState_{true, true};
};

class MrtController : public StateMachineController {
public:

  explicit MrtController(string name, ::ros::NodeHandle nodeHandle, std::unique_ptr<CentroidalModelMrtInterface> centroidalModelInterface, YAML::Node &cfg, string hw_path);

  ~MrtController() = default;

  void runMrt() override;
  bool resetMrt() override;

  void sendMotionTarget(Vec3f absBaseVelTarg_b, Vec3f deltaAngTarg_b, bool update) override;
  void sendGait(int gaitIndex, bool update) override;

  void updateCurrentObservation();
  void updateContactState();
  void updateEstimation();
  void updateCheatEstimation();

  void getMpcPolicy();
  void calculateJointTorque();

  void loggerUpdate() {
    for(int i=0;i<measuredRbdState_.size();i++) setScopeEntry(i, measuredRbdState_[i]);
    
    auto info = centroidalModelInterface_->getCentroidalModelInfo();
    size_t startIndex = measuredRbdState_.size();
    size_t contactForceSize = info.inputDim-info.actuatedDofNum;
    for(int i=0;i<contactForceSize;i++) setScopeEntry(i+startIndex, mpcPolicy_.input[i]);

    getTorqueCommand();

    startIndex += contactForceSize; 
    for(int i=0;i<12;i++) setScopeEntry(i+startIndex, cmdTau_.tail<12>()[i]);

    startIndex += 12; 
    for(int i=0;i<12;i++) setScopeEntry(i+startIndex, pTarget_.tail<12>()[i]);

    startIndex += 12; 
    for(int i=0;i<12;i++) setScopeEntry(i+startIndex, dTarget_.tail<12>()[i]);

    startIndex += 12; 
    for(int i=0;i<3;i++) setScopeEntry(i+startIndex, robotState.baseRpyRate[i]);
  }

  void stop() override;

private:

  bool finishFlag_ = false;
  int print_cnt_mrt = 0;
  int print_freq_mrt = 1000;

  bool dummyObserver_, cheatEstimator_;

  Eigen::VectorXd jointKp_, jointKd_;

  std::unique_ptr<CentroidalModelMrtInterface> centroidalModelInterface_;
  ocs2::SystemObservation currentObs_, mpcPolicy_, mpcNextPolicy_;      //  CentroidalModel state and input
  
  // ocs2 MRT_ROS_Interface
  double mpcFreq_, mrtFreq_ = 1/control_dt_;
  int mpcThreadPriority_;
  std::atomic_bool firstMpc_{true};
  double startTime_;
  std::unique_ptr<ocs2::MRT_ROS_Interface> mrt_;
  std::thread mrtThread_;
  mutable std::mutex obsMutex_;  // for centroidalObs_

  // state estimator
  // CheatEstimation
  vector_t measuredRbdState_;
  ContactStateFilter filter{9}; // 例如，滤波器大小为5
  std::vector<bool> contactState_{true, true};
  std::unique_ptr<StateEstimate::PerceptiveState> stateEstimator_;

  std::unique_ptr<TSID_WBC> wbc_;
  VectorXd tauInv_, tauWbc_;

  benchmark::RepeatedTimer controllerTimer_, mutexTimer_, invTimer_;

  ros::Publisher motionTargetPublisher_;
  ros::Publisher gaitPublisher_;

#ifdef USE_SIM
  public:
    void setSimManager(std::shared_ptr<RaisimManager> simManager){simManager_ = simManager;}
  private:
    std::shared_ptr<RaisimManager> simManager_;
#endif
};

} // CentroidalModel
