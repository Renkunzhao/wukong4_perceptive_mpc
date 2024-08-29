/*
 * MrtController.cpp
 *
 *  Created on: 2024-5-18
 *      Author: Ren kunzhao
 */
#include <pinocchio/algorithm/kinematics.hpp>

#include "wukong4_hw_ros/MrtController.h"
#include <wukong4_hw_msgs/motionTarget.h>
#include <wukong4_hw_msgs/gaitIndex.h>

namespace CentroidalModel {

using namespace ocs2;

MrtController::MrtController(std::string name, ::ros::NodeHandle nodeHandle, std::unique_ptr<CentroidalModelMrtInterface> centroidalModelInterface, YAML::Node &cfg, string hw_path) :
    StateMachineController(std::move(name), cfg, hw_path), centroidalModelInterface_(std::move(centroidalModelInterface)){

  // Get node parameters
  std::string estimationFile, wbcFile;
  nodeHandle.getParam("/MrtController/estimationFile", estimationFile);
  nodeHandle.getParam("/MrtController/wbcFile", wbcFile);
  nodeHandle.param("/MrtController/mpc_freq", mpcFreq_, 100.);
  nodeHandle.param("/MrtController/mpc_priority", mpcThreadPriority_, 99);
  nodeHandle.param("/MrtController/dummy_observer", dummyObserver_, false);
  #ifdef USE_SIM
    nodeHandle.param("/MrtController/cheat_estimator", cheatEstimator_, false);
  #else
    cheatEstimator_ = false;
  #endif
  std::vector<double> joint_kp, joint_kd;
  nodeHandle.getParam("/MrtController/joint_kp", joint_kp);
  nodeHandle.getParam("/MrtController/joint_kd", joint_kd);
  if (!joint_kp.empty()) {jointKp_ = Eigen::Map<vector_t>(joint_kp.data(), joint_kp.size());}
  if (!joint_kd.empty()) {jointKd_ = Eigen::Map<vector_t>(joint_kd.data(), joint_kd.size());}
  ROS_INFO_STREAM("[Mrt] dummyObserver:" << dummyObserver_);
  ROS_INFO_STREAM("[Mrt] cheatEstimator:" << cheatEstimator_);

  motionTargetPublisher_= nodeHandle.advertise<wukong4_hw_msgs::motionTarget>("/wukong4_hw/motion_target", 1);  
  gaitPublisher_ = nodeHandle.advertise<wukong4_hw_msgs::gaitIndex>("/wukong4_hw/gait_index", 1);

  // state estimator
  StateEstimate::KinematicsFunc eeFunc_ = [this](const VectorXd& rbdState) -> pair<vector<Vector3d>, vector<Vector3d>> {
    auto info = centroidalModelInterface_->getCentroidalModelInfo();
    // leggedRobotInterface_ 中的 pinocchioInterface 可能会在其他地方调用，所以这里创建了一个副本，不可以用auto，否则就是引用
    PinocchioInterface pinocchioInterface = centroidalModelInterface_->getPinocchioInterface();

    const auto& model = pinocchioInterface.getModel();
    auto& data = pinocchioInterface.getData();
    size_t actuatedDofNum = info.actuatedDofNum;

    VectorXd qPino(info.generalizedCoordinatesNum);
    VectorXd vPino(info.generalizedCoordinatesNum);
    qPino.setZero();
    qPino.segment<3>(3) = rbdState.head<3>();  // Only set orientation, let position in origin.
    qPino.tail(actuatedDofNum) = rbdState.segment(6, actuatedDofNum);

    vPino.setZero();
    vPino.segment<3>(3) = getEulerAnglesZyxDerivativesFromGlobalAngularVelocity<scalar_t>(
        qPino.segment<3>(3),
        rbdState.segment<3>(info.generalizedCoordinatesNum));  // Only set angular velocity, let linear velocity be zero
    vPino.tail(actuatedDofNum) = rbdState.segment(6 + info.generalizedCoordinatesNum, actuatedDofNum);

    pinocchio::forwardKinematics(model, data, qPino, vPino);
    pinocchio::updateFramePlacements(model, data);
    auto eeKinematics = centroidalModelInterface_->getPinocchioEndEffectorKinematics().clone();
    eeKinematics->setPinocchioInterface(pinocchioInterface);

    const auto eePos = eeKinematics->getPosition(VectorXd());
    const auto eeVel = eeKinematics->getVelocity(VectorXd(), VectorXd());
    return make_pair(eePos, eeVel);
  };
  auto info = centroidalModelInterface_->getCentroidalModelInfo();
  stateEstimator_ = std::make_unique<StateEstimate::PerceptiveState>(nodeHandle, eeFunc_, info.actuatedDofNum, info.numThreeDofContacts+info.numSixDofContacts);
  stateEstimator_->loadSettings(estimationFile, true);

  // TSID_WBC
  wbc_ = std::make_unique<TSID_WBC>( centroidalModelInterface_->getPinocchioInterface(),
                                    centroidalModelInterface_->getCentroidalModelInfo(),
                                  centroidalModelInterface_->getPinocchioEndEffectorKinematics());
  wbc_->loadSettings(wbcFile, true);

  // MRT
  mrt_ = std::make_unique<ocs2::MRT_ROS_Interface>(robotName);
  mrt_->initRollout(&centroidalModelInterface_->getRollout());
  mrt_->launchNodes(nodeHandle);

}

void MrtController::stop(){
  FRC_INFO("[MrtController.stop] stop is called.");
  if (!finishFlag_) {
    finishFlag_ = true;
  }
  StateMachineController::stop();
}
 
bool MrtController::resetMrt(){
  if(firstMpc_){
    // initial state
    updateCurrentObservation();

    // initial command
    TargetTrajectories initTargetTrajectories({currentObs_.time}, {currentObs_.state}, {currentObs_.input});
    
    // Reset MPC node
    mrt_->resetMpcNode(initTargetTrajectories);
    ROS_INFO_STREAM("Waiting for the initial policy ...");
  }

  // Wait for the initial policy
  if(!mrt_->initialPolicyReceived()){
    mrt_->spinMRT();
    mrt_->setCurrentObservation(currentObs_);
    return false;
  }
  else{
    ROS_INFO_STREAM("Initial policy has been received.");

    /*
    * In a separate thread, check at a given frequency whether a new mpcPolicy has been received and store it internally in mrt_. 
    * The latest policy is retrieved through evaluatePolicy.
    */

    mrtThread_ = std::thread([&]() {
        while (!finishFlag_) {
            try {
                benchmark::RepeatedTimer mrtTimer;
                ocs2::executeAndSleep([&]() { 
                  // Update the current state of the system
                  std::lock_guard<std::mutex> lk(obsMutex_);
                  mrtTimer.startTimer();

                  mrt_->setCurrentObservation(currentObs_);

                  // Trigger MRT callbacks
                  mrt_->spinMRT();

                  // Update the policy if a new on was received
                  if (mrt_->updatePolicy()) {
                      // std::cout << "<<< New MPC policy starting at " << mrt_.getPolicy().timeTrajectory_.front() << "\n";
                  }

                  mrtTimer.endTimer();
                  if(mrtTimer.getLastIntervalInMilliseconds() > 1000.0/mrtFreq_){
                    std::cerr << "[Mrt] setCurrentObservation out of time " << mrtTimer.getLastIntervalInMilliseconds() << "ms." << std::endl;
                  }
                }, mpcFreq_);
            } 
            catch (const std::exception& e) {
                finishFlag_ = true;
                ROS_ERROR_STREAM("[wukong4_hw_ros thread] Error : " << e.what());
            }
        }
    });
    ocs2::setThreadPriority(mpcThreadPriority_, mrtThread_);

    return true;
  }
}

void MrtController::runMrt() {
  controllerTimer_.startTimer();

  mutexTimer_.startTimer();
  std::lock_guard<std::mutex> lk(obsMutex_);
  mutexTimer_.endTimer();

  updateCurrentObservation();
  getMpcPolicy();
  calculateJointTorque();
  loggerUpdate();

  // Update observers
  if(dummyObserver_){
    for (auto& observer : centroidalModelInterface_->getDummyObserverPtrVector()) {
      observer->update(currentObs_, mrt_->getPolicy(), mrt_->getCommand());
    }
  }

  /// check data communication
  if (print_cnt_mrt % print_freq_mrt == 0) {
    print_cnt_mrt = 0;
    // std::cerr << "\n### Mrt Controller Benchmarking";
    // std::cerr << "\n###   Maximum : " << controllerTimer_.getMaxIntervalInMilliseconds() << "[ms].";
    // std::cerr << "\n###   Average : " << controllerTimer_.getAverageInMilliseconds() << "[ms].";
    // std::cerr << "\n###   Latest  : " << controllerTimer_.getLastIntervalInMilliseconds() << "[ms]." << std::endl;
    // std::cout << "[WBC] tau: " << tauWbc_.tail<12>().transpose() << std::endl;
    // std::cout << "[Inv] tau: " << tauInv_.tail<12>().transpose() << std::endl;
    // std::cout << "[Mrt]: " << cmdTau_.transpose().tail<12>() << std::endl;
  }
  print_cnt_mrt += 1;

  controllerTimer_.endTimer();

  // check time
  if(controllerTimer_.getLastIntervalInMilliseconds() > 1000.0/mrtFreq_){
    std::cerr << "[Mrt] mrt   time " << controllerTimer_.getLastIntervalInMilliseconds() << "ms." << std::endl;
    std::cerr << "[Mrt] mutex time " << mutexTimer_.getLastIntervalInMilliseconds() << "ms." << std::endl;
    std::cerr << "[Mrt] inv   time " << invTimer_.getLastIntervalInMilliseconds() << "ms." << std::endl;
  }
}

void MrtController::updateCurrentObservation(){
  if(firstMpc_){
    startTime_ = *timePtr_;
    firstMpc_ = false;
  }
  currentObs_.time = *timePtr_ - startTime_;

  updateContactState();
  if(cheatEstimator_) updateCheatEstimation();
  else updateEstimation();

  // for real robot set angular vel as 0
  // measuredRbdState_.segment(18,3).setZero();

  // for raisim set angular vel in z axis as 0
  // measuredRbdState_[20] = 0;

  // for raisim 增加突变


  // for raisim 增加噪声和突变
  std::mt19937 generator(std::random_device{}());
  std::uniform_real_distribution<double> distribution(-0.05, 0.05);
  if (print_cnt_mrt % print_freq_mrt == 0) {
    for(int i=18;i<21;i++) measuredRbdState_[i] += 5*distribution(generator);
  }
  else{
    for(int i=18;i<21;i++) measuredRbdState_[i] += distribution(generator);
  }

  // for real robot 设置最大最小值
  // auto anlVelBase = measuredRbdState_.segment(18,3);
  // for(int i=0;i<3;i++){
  //   if(anlVelBase[i]>0.02) anlVelBase[i]=0.02;
  //   if(anlVelBase[i]<-0.02) anlVelBase[i]=-0.02;
  // }
  // measuredRbdState_.segment(18,3) = anlVelBase;

  auto stateIput = centroidalModelInterface_->rbdStateToStateInput(measuredRbdState_);
  currentObs_.state = stateIput.first;
  currentObs_.input = stateIput.second;   // useless, mpc don't take care of current input
  currentObs_.input.setZero();
}

void MrtController::updateContactState(){
  // TODO contactFlag here is not the real contact mode, need a contact detector

  contactState_ = centroidalModelInterface_->getContactFlags(currentObs_.mode);
  currentObs_.mode = mpcPolicy_.mode;
}

void MrtController::updateEstimation(){
  // stateEstimator_->updateJointStates(centroidalModelInterface_->jointOrderHwToRbd(jointPos_.tail<12>()),
                                    //  centroidalModelInterface_->jointOrderHwToRbd(jointVel_.tail<12>()));
  stateEstimator_->updateJointStates(centroidalModelInterface_->jointOrderHwToRbd(robotState.motorPosition.tail<12>().cast<double>()),
                                     centroidalModelInterface_->jointOrderHwToRbd(robotState.motorVelocity.tail<12>().cast<double>()));
  stateEstimator_->updateContact(contactState_);

  Eigen::Quaternion<scalar_t> q(baseQuat(0), baseQuat(1), baseQuat(2), baseQuat(3));
  // The acceleration fluctuations in Raisim are too large to be usable.
  // stateEstimator_->updateImu(q, baseAngVel_b.cast<double>(), baseLinAcc_b.cast<double>());
  stateEstimator_->updateImu(q, robotState.baseRpyRate.cast<double>(), baseLinAcc_b.cast<double>());
  // stateEstimator_->updateImu(q, baseAngVel_b.cast<double>(), {0,0,9.8});
  measuredRbdState_ = stateEstimator_->update();
}

void MrtController::updateCheatEstimation(){
#ifdef USE_SIM
  /**
  * @brief cheat contact detection
  * @note order in contactForce is R L
  */
  filter.update(simManager_->getContactState());
  contactState_ = filter.getContactState();
  currentObs_.mode = centroidalModelInterface_->getContactMode(contactState_);

  int gcDim, gvDim;
  simManager_->getDof(gcDim, gvDim);
  Eigen::VectorXd gc(gcDim), gv(gvDim), gf(gvDim);
  simManager_->getPrivilegeStates(gc, gv, gf);

  measuredRbdState_ = centroidalModelInterface_->raisimStateToRbdState(gc, gv);
#endif
}

void MrtController::getMpcPolicy() {
  // Evaluate the current policy
  mpcPolicy_.time = currentObs_.time;
  mrt_->evaluatePolicy(currentObs_.time, currentObs_.state, mpcPolicy_.state, mpcPolicy_.input, mpcPolicy_.mode);

  mpcNextPolicy_.time = currentObs_.time + control_dt_;
  mrt_->rolloutPolicy(currentObs_.time, currentObs_.state, control_dt_, mpcNextPolicy_.state, mpcNextPolicy_.input, mpcNextPolicy_.mode);
}

void MrtController::calculateJointTorque(){
  // tauWbc_ = wbc_->update(centroidalObs_, centroidalPolicy_, centroidalNextPolicy_, contactState_);

  invTimer_.startTimer();
  tauInv_ = centroidalModelInterface_->inputToTorque(mpcPolicy_.state, mpcPolicy_.input, 
                                                    VectorXd::Zero(centroidalModelInterface_->getCentroidalModelInfo().actuatedDofNum),
                                                    measuredRbdState_);
  invTimer_.endTimer();

  pGain_ = jointKp_;
  dGain_ = jointKd_;

  pTarget_.head<9>() << initJntPos.head<9>().cast<double>();
  dTarget_.head<9>().setZero();
  ffTau_.head<9>().setZero();

  pTarget_.tail<12>() = centroidalModelInterface_->jointOrderRbdToHw(mpcPolicy_.state.tail<12>());
  dTarget_.tail<12>() = centroidalModelInterface_->jointOrderRbdToHw(mpcPolicy_.input.tail<12>());
  ffTau_.tail<12>() = centroidalModelInterface_->jointOrderRbdToHw(tauInv_.tail<12>());

}

void MrtController::sendMotionTarget(Vec3f absBaseVelTarg_b, Vec3f deltaAngTarg_b, bool update){
    // transform target to ros msgs
    wukong4_hw_msgs::motionTarget msg;
    msg.absBaseVelTarg_b.reserve(3);
    msg.deltaAngTarg_b.reserve(3);
    for(int index = 0; index < 3; index++){
        msg.absBaseVelTarg_b.push_back(absBaseVelTarg_b(index));
        msg.deltaAngTarg_b.push_back(deltaAngTarg_b(index));
    } 

    if(update) {
      motionTargetPublisher_.publish(msg);
      std::cout<<"[Mrt Ctrl] absBaseVelTarg_b: "<<absBaseVelTarg_b.transpose()<<std::endl;
      std::cout<<"[Mrt Ctrl] deltaAngTarg_b: "<<deltaAngTarg_b.transpose()<<std::endl;
    }
}

void MrtController::sendGait(int gaitIndex, bool update){
  wukong4_hw_msgs::gaitIndex msg;
  msg.gaitIndex = gaitIndex;

  if(update) {
    gaitPublisher_.publish(msg);
    std::cout<<"[Mrt Ctrl] gaitIndex: "<<gaitIndex<<std::endl;
  }
}

} // CentroidalModel