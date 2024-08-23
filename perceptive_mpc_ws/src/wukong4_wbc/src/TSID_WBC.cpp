/*
 * TSID_WBC.cpp
 *
 *  Created on: 2024-3-27
 *      Author: Ren kunzhao
 */
#include <ocs2_core/misc/LoadData.h>

#include "wukong4_wbc/TSID_WBC.h"

TSID_WBC::TSID_WBC(PinocchioInterface pinocchioInterface, CentroidalModelInfo centroidalModelInfo,
                             const PinocchioEndEffectorKinematics& endEffectorKinematics)
    : pinocchioInterface_(pinocchioInterface),
      info_(centroidalModelInfo),
      mapping_(centroidalModelInfo),
      rbdConversions_(std::move(pinocchioInterface), std::move(centroidalModelInfo)),
      eeKinematics_(endEffectorKinematics.clone()) {
    numDecisionVars_ = info_.generalizedCoordinatesNum + 6 * info_.numSixDofContacts;  // TODO：这里要不要根据mode动态调整？
    mapping_.setPinocchioInterface(pinocchioInterface_);
    eeKinematics_->setPinocchioInterface(pinocchioInterface_);
    mpcPolicy_.input = VectorXd::Zero(info_.inputDim);
}

void TSID_WBC::loadSettings(const std::string& fileName, bool verbose){
  if (verbose) {
    std::cerr << "\n#### TSID_WBCSettings:\n";
    std::cerr << "#### =============================================================================" << std::endl;
  }

  boost::property_tree::ptree pt;
  boost::property_tree::read_info(fileName, pt);
  const std::string wbcFieldName = "wbc.";

  int qpSolverType;
  bool qpSolverVerbose;
  loadData::loadPtreeValue(pt, qpSolverType, wbcFieldName + "QP.solver", verbose);
  loadData::loadPtreeValue(pt, qpSolverVerbose, wbcFieldName + "QP.verbose", verbose);
  qpSolver_ = std::make_unique<QPSolver>(static_cast<QPSolver::Type>(qpSolverType), qpSolverVerbose);

  loadData::loadPtreeValue(pt, frictionCoeff_, wbcFieldName + "frictionConstraint.frictionCoeff", verbose);
  loadData::loadPtreeValue(pt, feetLength_, wbcFieldName + "frictionConstraint.feetLength", verbose);
  loadData::loadPtreeValue(pt, feetWidth_, wbcFieldName + "frictionConstraint.feetWidth", verbose);

  frictionPyramic = MatrixXd::Zero(5, 6);
  frictionPyramic <<
                  1,  0, -frictionCoeff_, 0, 0, 0,
                  0,  1, -frictionCoeff_, 0, 0, 0,
                 -1,  0, -frictionCoeff_, 0, 0, 0,
                  0, -1, -frictionCoeff_, 0, 0, 0,
                  0,  0, -1,              0, 0, 0;
                //   0,  0, -feetWidth_,    -1, 0, 0,
                //   0,  0, -feetWidth_,     1, 0, 0,
                //   0,  0, -feetLength_,    0,-1, 0,
                //   0,  0, -feetLength_,    0, 1, 0,
                //  -feetWidth_, -feetLength_, -(feetLength_ + feetWidth_) * frictionCoeff_,  frictionCoeff_,  frictionCoeff_, -1,
                //  -feetWidth_,  feetLength_, -(feetLength_ + feetWidth_) * frictionCoeff_,  frictionCoeff_, -frictionCoeff_, -1,
                //   feetWidth_, -feetLength_, -(feetLength_ + feetWidth_) * frictionCoeff_, -frictionCoeff_,  frictionCoeff_, -1,
                //   feetWidth_,  feetLength_, -(feetLength_ + feetWidth_) * frictionCoeff_, -frictionCoeff_, -frictionCoeff_, -1,
                //   feetWidth_,  feetLength_, -(feetLength_ + feetWidth_) * frictionCoeff_,  frictionCoeff_,  frictionCoeff_,  1,
                //   feetWidth_, -feetLength_, -(feetLength_ + feetWidth_) * frictionCoeff_,  frictionCoeff_, -frictionCoeff_,  1,
                //  -feetWidth_,  feetLength_, -(feetLength_ + feetWidth_) * frictionCoeff_, -frictionCoeff_,  frictionCoeff_,  1,
                //  -feetWidth_, -feetLength_, -(feetLength_ + feetWidth_) * frictionCoeff_, -frictionCoeff_, -frictionCoeff_,  1;

  tauMin_ = -200 * VectorXd::Ones(info_.actuatedDofNum);
  tauMax_ = 200 * VectorXd::Ones(info_.actuatedDofNum);

  weightSwing_ = VectorXd::Zero(6*info_.numSixDofContacts);
  weightBase_ = VectorXd::Zero(6);
  weightLambda_ = VectorXd::Zero(6*info_.numSixDofContacts);

  std::vector<double> pGainsVec, dGainsVec, weightVec;
  loadData::loadStdVector(fileName, wbcFieldName + "baseTask.pGains", pGainsVec, verbose);
  if (!pGainsVec.empty()) {pBase_ = Eigen::Map<vector_t>(pGainsVec.data(), pGainsVec.size());}
  loadData::loadStdVector(fileName, wbcFieldName + "baseTask.dGains", dGainsVec, verbose);
  if (!dGainsVec.empty()) {dBase_ = Eigen::Map<vector_t>(dGainsVec.data(), dGainsVec.size());}
  loadData::loadStdVector(fileName, wbcFieldName + "baseTask.weight", weightVec, verbose);
  weightBase_= Eigen::Map<vector_t>(weightVec.data(), weightVec.size());


  pGainsVec.clear();
  dGainsVec.clear();
  weightVec.clear();
  loadData::loadStdVector(fileName, wbcFieldName + "swingLegTask.pGains", pGainsVec, verbose);
  if (!pGainsVec.empty()) {pSwing_ = Eigen::Map<vector_t>(pGainsVec.data(), pGainsVec.size());}
  loadData::loadStdVector(fileName, wbcFieldName + "swingLegTask.dGains", dGainsVec, verbose);
  if (!dGainsVec.empty()) {dSwing_ = Eigen::Map<vector_t>(dGainsVec.data(), dGainsVec.size());}
  loadData::loadStdVector(fileName, wbcFieldName + "swingLegTask.weight", weightVec, verbose);
  if (!weightVec.empty()) {
    weightSwing_.head<6>() = Eigen::Map<vector_t>(weightVec.data(), weightVec.size());
    weightSwing_.tail<6>() = Eigen::Map<vector_t>(weightVec.data(), weightVec.size());
  }
  std::cout << "weightSwing_:" << weightSwing_.transpose() << std::endl;

  weightVec.clear();
  loadData::loadStdVector(fileName, wbcFieldName + "contactWrenchTask.weight", weightVec, verbose);
  if (!weightVec.empty()) {
    weightLambda_.head<6>() = Eigen::Map<vector_t>(weightVec.data(), weightVec.size());
    weightLambda_.tail<6>() = Eigen::Map<vector_t>(weightVec.data(), weightVec.size());
  }
}

VectorXd TSID_WBC::update(const SystemObservation& currentObs, const SystemObservation& mpcPolicy, const SystemObservation& mpcNextPolicy,
                          const std::vector<bool>& contactFlag){
    currentObs_ = currentObs;
    mpcNextPolicy_ = mpcPolicy_;
    mpcPolicy_ = mpcPolicy;

    contactFlag_ = contactFlag;
    numContacts_ = 0;
    for (bool flag:contactFlag_){if(flag) numContacts_++;}
    // std::cout << "[Debug] numContacts_" << numContacts_ << std::endl;

    const auto& model = pinocchioInterface_.getModel();
    auto& data = pinocchioInterface_.getData();
    qCurrent_ = mapping_.getPinocchioJointPosition(currentObs_.state);
    updateCentroidalDynamics(pinocchioInterface_, info_, qCurrent_);
    dqCurrent_ = mapping_.getPinocchioJointVelocity(currentObs_.state, currentObs_.input);

    qDesired_ = mapping_.getPinocchioJointPosition(mpcPolicy_.state);
    updateCentroidalDynamics(pinocchioInterface_, info_, qCurrent_);
    dqDesired_ = mapping_.getPinocchioJointVelocity(mpcPolicy_.state, mpcPolicy_.input);

    // EOM
    AEOM_ = MatrixXd::Zero(6, numDecisionVars_);
    bEOM_ = VectorXd::Zero(6, 1);

    pin::crba(model, data, qCurrent_);
    data.M.triangularView<Eigen::StrictlyLower>() = data.M.transpose().triangularView<Eigen::StrictlyLower>();
    Mbase_ = data.M.topRows(6);
    Mjoint_ = data.M.bottomRows(info_.actuatedDofNum);

    pin::nonLinearEffects(model, data, qCurrent_, dqCurrent_);
    hbase_ = data.nle.head(6);
    hjoint_ = data.nle.tail(info_.actuatedDofNum);

    pin::computeJointJacobians(model, data, qCurrent_);
    pin::computeJointJacobiansTimeVariation(model, data, qCurrent_, dqCurrent_);

    Jbase_ = MatrixXd::Zero(6, info_.generalizedCoordinatesNum);
    dJbase_ = MatrixXd::Zero(6, info_.generalizedCoordinatesNum);
    // pin::getFrameJacobian(model, data, info_.baseFrameId, pin::LOCAL_WORLD_ALIGNED, Jbase_);
    // pin::getFrameJacobianTimeVariation(model, data, info_.baseFrameId, pin::LOCAL_WORLD_ALIGNED, dJbase_);

    JSupport_ = MatrixXd::Zero(6*info_.numSixDofContacts, info_.generalizedCoordinatesNum);
    dJSupport_ = MatrixXd::Zero(6*info_.numSixDofContacts, info_.generalizedCoordinatesNum);
    JSwing_ = MatrixXd::Zero(6*info_.numSixDofContacts, info_.generalizedCoordinatesNum);
    dJSwing_ = MatrixXd::Zero(6*info_.numSixDofContacts, info_.generalizedCoordinatesNum);
    for (int i = 0; i < info_.numSixDofContacts; i++) {
      if(contactFlag_[i]){    // support leg
        pin::getFrameJacobian(model, data, info_.endEffectorFrameIndices[i], pin::LOCAL_WORLD_ALIGNED, JSupport_.block(6*i, 0, 6, info_.generalizedCoordinatesNum));
        pin::getFrameJacobianTimeVariation(model, data, info_.endEffectorFrameIndices[i], pin::LOCAL_WORLD_ALIGNED, dJSupport_.block(6*i, 0, 6, info_.generalizedCoordinatesNum));
      }
      else{                   // swing leg
        pin::getFrameJacobian(model, data, info_.endEffectorFrameIndices[i], pin::LOCAL_WORLD_ALIGNED, JSwing_.block(6*i, 0, 6, info_.generalizedCoordinatesNum));
        pin::getFrameJacobianTimeVariation(model, data, info_.endEffectorFrameIndices[i], pin::LOCAL_WORLD_ALIGNED, dJSwing_.block(6*i, 0, 6, info_.generalizedCoordinatesNum));
      }
    }

    AEOM_.leftCols(info_.generalizedCoordinatesNum) = Mbase_;
    AEOM_.rightCols(6*info_.numSixDofContacts) = -JSupport_.leftCols(6).transpose();
    bEOM_ = -hbase_;

    // contact no motion
    AContact_ = MatrixXd::Zero(6*info_.numSixDofContacts, numDecisionVars_);
    bContact_ = VectorXd::Zero(6*info_.numSixDofContacts, 1);
    AContact_.leftCols(info_.generalizedCoordinatesNum) = JSupport_;
    bContact_ = -dJSupport_*dqCurrent_;

    // friction constraint
    auto nRow = frictionPyramic.rows();
    auto nCol = frictionPyramic.cols();
    DLambda_ = MatrixXd::Zero(nRow*info_.numSixDofContacts, numDecisionVars_);
    lLambda_ = - std::numeric_limits<double>::infinity() * VectorXd::Ones(DLambda_.rows(), 1);
    // uLambda_ = std::numeric_limits<double>::infinity() * VectorXd::Ones(DLambda_.rows(), 1);
    uLambda_ = VectorXd::Zero(DLambda_.rows(), 1);
    for (int i = 0; i < info_.numSixDofContacts; i++) {
      if(contactFlag_[i]){    // support leg
        DLambda_.block(nRow*i, info_.generalizedCoordinatesNum + nCol*i, nRow, nCol) = frictionPyramic;
      }
    }

    // torque limit
    DTau_ = MatrixXd::Zero(info_.actuatedDofNum, numDecisionVars_);
    lTau_ = VectorXd::Zero(info_.actuatedDofNum, 1);
    uTau_ = VectorXd::Zero(info_.actuatedDofNum, 1);
    DTau_.leftCols(info_.generalizedCoordinatesNum) = Mjoint_;
    DTau_.rightCols(6*info_.numSixDofContacts) = - JSupport_.rightCols(info_.actuatedDofNum).transpose();
    lTau_ = tauMin_ - hjoint_;
    uTau_ = tauMax_ - hjoint_;

    // base tracking
    ABase_ = MatrixXd::Zero(6, numDecisionVars_);
    bBase_ = VectorXd::Zero(6, 1);
    ABase_.leftCols(info_.generalizedCoordinatesNum) = Jbase_;
    // 这里的躯干速度、加速度中角度部分是角速度和角加速度，而状态中是ZYX欧拉角变化率
    Vector6d desiredBasePose, desiredBaseVel, desiredBaseAcc, currentBaseVel, poseErr;
    // 根据两次mpc policy中的关节速度计算期望关节加速度，这里的时间间隔应该大于等于WbC频率
    double dt = mpcNextPolicy_.time - mpcPolicy_.time;
    auto desiredJointAcc = getJointVelocities(mpcNextPolicy_.input - mpcPolicy_.input, info_) / dt;
    // VectorXd desiredJointAcc = VectorXd::Zero(info_.actuatedDofNum);
    // 计算躯干期望加速度
    rbdConversions_.computeBaseKinematicsFromCentroidalModel(mpcPolicy_.state, mpcPolicy_.input, desiredJointAcc, 
                                                            desiredBasePose, desiredBaseVel, desiredBaseAcc);

    currentBaseVel.head<3>() = dqCurrent_.head(3);
    currentBaseVel.tail<3>() = getGlobalAngularVelocityFromEulerAnglesZyxDerivatives<double>(qCurrent_.segment<3>(3), dqCurrent_.segment<3>(3));
    // 将Zyx欧拉角的误差转为角速度，实现欧拉角的boxminus
    poseErr = desiredBasePose - qCurrent_.head<6>();
    poseErr.tail<3>() = getGlobalAngularVelocityFromEulerAnglesZyxDerivatives<double>(qCurrent_.segment<3>(3), poseErr.tail<3>());
    bBase_ = desiredBaseAcc + pBase_.cwiseProduct(poseErr)
                            + dBase_.cwiseProduct(desiredBaseVel - currentBaseVel)
                            - dJbase_ * dqCurrent_;

    // swing leg tracking
    ASwing_ = MatrixXd::Zero(6*info_.numSixDofContacts, numDecisionVars_);
    bSwing_ = VectorXd::Zero(6*info_.numSixDofContacts);
    pin::forwardKinematics(model, data, qCurrent_, dqCurrent_);
    pin::updateFramePlacements(model, data);
    auto currentEEPos = eeKinematics_->getPosition(VectorXd());
    auto currentEEVel = eeKinematics_->getVelocity(VectorXd(), VectorXd());

    pin::forwardKinematics(model, data, qDesired_, dqDesired_);
    pin::updateFramePlacements(model, data);
    auto desiredEEPos = eeKinematics_->getPosition(VectorXd());
    auto desiredEEVel = eeKinematics_->getVelocity(VectorXd(), VectorXd());
    ASwing_.leftCols(info_.generalizedCoordinatesNum) = JSwing_;
    for (int i = 0; i < info_.numSixDofContacts; i++) {
      if(!contactFlag_[i]){    // swing leg
        bSwing_.segment<3>(6*i) = pSwing_.head<3>().cwiseProduct(desiredEEPos[i] - currentEEPos[i])
                                + dSwing_.head<3>().cwiseProduct(desiredEEVel[i] - currentEEVel[i]);
      }
    }
    bSwing_ -= dJSwing_*dqCurrent_;

    // contact wrench tracking
    ALambda_ = MatrixXd::Zero(6*info_.numSixDofContacts, numDecisionVars_);
    bLambda_ = mpcPolicy_.input.head(6*info_.numSixDofContacts);
    // ALambda_.rightCols(6*info_.numSixDofContacts) = MatrixXd::Identity(6*info_.numSixDofContacts, 6*info_.numSixDofContacts);
    for (int i = 0; i < info_.numSixDofContacts; i++) {
      if(contactFlag_[i]){    // support leg
        ALambda_.block<6,6>(6*i, info_.generalizedCoordinatesNum + 6*i) = Matrix6d::Identity();
      }
    }                                         

    auto nc = AEOM_.rows() + AContact_.rows() + DTau_.rows() + DLambda_.rows();
    MatrixXd P(numDecisionVars_, numDecisionVars_), A(nc, numDecisionVars_);
    VectorXd q(numDecisionVars_), l(nc), u(nc);
    P =   ASwing_.transpose()  *  weightSwing_.asDiagonal()  * ASwing_
        + ABase_.transpose()   *  weightBase_.asDiagonal()   * ABase_
        + ALambda_.transpose() *  weightLambda_.asDiagonal() * ALambda_;
    q =  - bSwing_.transpose()  * weightSwing_.asDiagonal()  * ASwing_
         - bBase_.transpose()   * weightBase_.asDiagonal()   * ABase_
         - bLambda_.transpose() * weightLambda_.asDiagonal() * ALambda_;
    A << AEOM_,
         AContact_,
         DTau_,
         DLambda_;
    l << bEOM_,
         bContact_,
         lTau_,
         lLambda_;
    u << bEOM_,
         bContact_,
         uTau_,
         uLambda_;

    qpSolver_->updateQPMatrix(P, q, A, l, u);
    auto x = qpSolver_->solveQP();
    VectorXd ddq(info_.generalizedCoordinatesNum), lambda(6*info_.numSixDofContacts);
    ddq = x.head(info_.generalizedCoordinatesNum);
    VectorXd dGainsWbc = 50 * VectorXd::Ones(info_.generalizedCoordinatesNum);
    dGainsWbc.head<6>().setZero();
    lambda = x.tail(6*info_.numSixDofContacts);
    tauWbc_ = Mjoint_*ddq + hjoint_ - JSupport_.rightCols(info_.actuatedDofNum).transpose()*lambda;

    updateInv();

    VectorXd pGains(18), dGains(18);
    dGains.tail<12>().setConstant(50);
    auto measuredRbdState = rbdConversions_.computeRbdStateFromCentroidalModel(currentObs_.state, currentObs_.input);
    auto tau = rbdConversions_.computeRbdTorqueFromCentroidalModelPD(mpcPolicy_.state, mpcPolicy_.input, VectorXd::Zero(12), measuredRbdState, pGains, dGains);
    
    if (printNum_ % 50 == 0) {
      printNum_ = 0;
      // std::cout << "mode:   " << mpcPolicy_.mode << std::endl;
      // std::cout << "lambda: " << lambda.transpose() << std::endl;
      // std::cout << "input:  " << mpcPolicy_.input.head<12>().transpose() << std::endl;
      // std::cout << "ddq: " << ddq.transpose() << std::endl;
      // std::cout << "aac: " << aAugmented.transpose() << std::endl;
      // std::cout << "pdF: " << pdFeedback.transpose() << std::endl;
      // std::cout << "tauwbc:  " << tauWbc_.transpose() << std::endl;
      // std::cout << "tauInv:  " << tauInv_.tail<12>().transpose() << std::endl;
      // std::cout << "tauRnea: " << tauRnea_.tail<12>().transpose() << std::endl;

      // std::cout << "A: " << A.transpose() << std::endl;
      // std::cout << "l: " << l.transpose() << std::endl;
      // std::cout << "u: " << u.transpose() << std::endl;
    }
    printNum_++;
    return tau;
}

VectorXd TSID_WBC::updateInv(){
  const auto& model = pinocchioInterface_.getModel();
  auto& data = pinocchioInterface_.getData();

  // 这里的躯干速度、加速度中角度部分是角速度和角加速度，而状态中是ZYX欧拉角变化率
  Vector6d desiredBasePose, desiredBaseVel, desiredBaseAcc;
  // 根据两次mpc policy中的关节速度计算期望关节加速度，这里的时间间隔应该大于等于WbC频率
  double dt = mpcNextPolicy_.time - mpcPolicy_.time;
  auto desiredJointAcc = getJointVelocities(mpcNextPolicy_.input - mpcPolicy_.input, info_) / dt;
  // VectorXd desiredJointAcc = VectorXd::Zero(info_.actuatedDofNum);
  // 计算躯干期望加速度
  rbdConversions_.computeBaseKinematicsFromCentroidalModel(mpcPolicy_.state, mpcPolicy_.input, desiredJointAcc, 
                                                          desiredBasePose, desiredBaseVel, desiredBaseAcc);

  VectorXd qDesired(info_.generalizedCoordinatesNum), vDesired(info_.generalizedCoordinatesNum), aDesired(info_.generalizedCoordinatesNum);
  qDesired << desiredBasePose, centroidal_model::getJointAngles(mpcPolicy_.state, info_);
  Vector3d desiredZyxDerivatives = getEulerAnglesZyxDerivativesFromGlobalAngularVelocity<scalar_t>(desiredBasePose.tail<3>(), desiredBaseVel.tail<3>());
  vDesired << desiredBaseVel.head<3>(), desiredZyxDerivatives, centroidal_model::getJointVelocities(mpcPolicy_.input, info_);
  // Vector3d desiredZyxSencondDerivatives = getEulerAnglesZyxDerivativesFromGlobalAngularAcceleration<scalar_t>(desiredBasePose.tail<3>(), desiredZyxDerivatives, desiredBaseAcc.tail<3>());
  // aDesired << desiredBaseAcc.head<3>(), desiredZyxSencondDerivatives , desiredJointAcc;  // TODO desiredBaseAcceleration should be transfer to secondDerivativesEulerAngles

  pinocchio::container::aligned_vector<pinocchio::Force> fextDesired(model.njoints, pinocchio::Force::Zero());
  for (size_t i = info_.numThreeDofContacts; i < info_.numThreeDofContacts + info_.numSixDofContacts; i++) {
    const auto frameIndex = info_.endEffectorFrameIndices[i];
    const auto jointIndex = model.frames[frameIndex].parent;
    const Vector3d translationJointFrameToContactFrame = model.frames[frameIndex].placement.translation();
    const Matrix3d rotationWorldFrameToJointFrame = data.oMi[jointIndex].rotation().transpose();
    const Vector3d contactForce = rotationWorldFrameToJointFrame * centroidal_model::getContactForces(mpcPolicy_.input, i, info_);
    const Vector3d contactTorque = rotationWorldFrameToJointFrame * centroidal_model::getContactTorques(mpcPolicy_.input, i, info_);
    fextDesired[jointIndex].linear() = contactForce;
    fextDesired[jointIndex].angular() = translationJointFrameToContactFrame.cross(contactForce) + contactTorque;
  }

  auto measuredRbdState = rbdConversions_.computeRbdStateFromCentroidalModel(currentObs_.state, currentObs_.input);
  // measured
  vector_t qMeasured(info_.generalizedCoordinatesNum), vMeasured(info_.generalizedCoordinatesNum);
  qMeasured.head<3>() = measuredRbdState.segment<3>(3);
  qMeasured.segment<3>(3) = measuredRbdState.head<3>();
  qMeasured.tail(info_.actuatedDofNum) = measuredRbdState.segment(6, info_.actuatedDofNum);
  vMeasured.head<3>() = measuredRbdState.segment<3>(info_.generalizedCoordinatesNum + 3);
  vMeasured.segment<3>(3) = getEulerAnglesZyxDerivativesFromGlobalAngularVelocity<scalar_t>(
      qMeasured.segment<3>(3), measuredRbdState.segment<3>(info_.generalizedCoordinatesNum));
  vMeasured.tail(info_.actuatedDofNum) = measuredRbdState.segment(info_.generalizedCoordinatesNum + 6, info_.actuatedDofNum);

  VectorXd pGains = VectorXd::Zero(info_.generalizedCoordinatesNum);
  VectorXd dGains = 50 * VectorXd::Ones(info_.generalizedCoordinatesNum);
  dGains.head<6>().setZero();

  // PD feedback augmentation
  const vector_t pdFeedback = pGains.cwiseProduct(qDesired - qMeasured) + dGains.cwiseProduct(vDesired - vMeasured);

  // feedforward plus PD on acceleration level
  const vector_t aAugmented = aDesired + pdFeedback;
  tauRnea_ = pinocchio::rnea(model, data, qDesired, vDesired, aAugmented, fextDesired);

  pin::crba(model, data, qDesired);
  data.M.triangularView<Eigen::StrictlyLower>() = data.M.transpose().triangularView<Eigen::StrictlyLower>();
  pin::nonLinearEffects(model, data, qDesired, vDesired);
  pin::computeJointJacobians(model, data, qDesired);
  MatrixXd Jc;
  Jc = MatrixXd::Zero(6*info_.numSixDofContacts, info_.generalizedCoordinatesNum);
  for (int i = 0; i < info_.numSixDofContacts; i++) {
    if(contactFlag_[i]){    // support leg
      pin::getFrameJacobian(model, data, info_.endEffectorFrameIndices[i], pin::LOCAL_WORLD_ALIGNED, Jc.block(6*i, 0, 6, info_.generalizedCoordinatesNum));
    }
  }
  tauInv_ = data.M * aAugmented + data.nle - Jc.transpose() * mpcPolicy_.input.head(6*info_.numSixDofContacts);

  return tauRnea_;
}
