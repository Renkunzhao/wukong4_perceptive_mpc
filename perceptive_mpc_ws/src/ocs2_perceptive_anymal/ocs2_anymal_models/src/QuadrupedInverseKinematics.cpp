#include "ocs2_anymal_models/QuadrupedInverseKinematics.h"

// Pinocchio
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <ocs2_switched_model_interface/core/Rotations.h>
#include <Eigen/Geometry>
#include <unsupported/Eigen/Polynomials>

namespace anymal {

QuadrupedInverseKinematics::QuadrupedInverseKinematics(const FrameDeclaration& frameDeclaration,
                                                       const ocs2::PinocchioInterface& pinocchioInterface)
                                                       : frameDeclaration_(frameDeclaration),
                                                       pinocchioInterface_(pinocchioInterface) {
  auto data = pinocchioInterface_.getData();
  const auto& model = pinocchioInterface_.getModel();

  switched_model::joint_coordinate_t zeroConfiguration(switched_model::joint_coordinate_t::Zero());
  pinocchio::forwardKinematics(model, data, zeroConfiguration);
  pinocchio::updateFramePlacements(model, data);

  for (size_t leg = 0; leg < switched_model::NUM_3Dof_CONTACT_POINTS; ++leg) {
  }

  for (size_t leg = switched_model::NUM_3Dof_CONTACT_POINTS; leg < switched_model::NUM_CONTACT_POINTS; ++leg) {
    if (frameDeclaration.legs[leg].joints.size() != 6) {
      throw std::runtime_error("[QuadrupedInverseKinematics] analytical inverse kinematics only valid for 6 joints per leg");
    }

    const auto& hipzTransform = data.oMf[QuadrupedPinocchioMapping::getBodyId(frameDeclaration.legs[leg].joints[0], pinocchioInterface)];
    const auto& hipxTransform = data.oMf[QuadrupedPinocchioMapping::getBodyId(frameDeclaration.legs[leg].joints[1], pinocchioInterface)];
    const auto& hipyTransform = data.oMf[QuadrupedPinocchioMapping::getBodyId(frameDeclaration.legs[leg].joints[2], pinocchioInterface)];
    const auto& kneeTransform = data.oMf[QuadrupedPinocchioMapping::getBodyId(frameDeclaration.legs[leg].joints[3], pinocchioInterface)];
    const auto& ankleyTransform = data.oMf[QuadrupedPinocchioMapping::getBodyId(frameDeclaration.legs[leg].joints[4], pinocchioInterface)];
    const auto& anklexTransform = data.oMf[QuadrupedPinocchioMapping::getBodyId(frameDeclaration.legs[leg].joints[5], pinocchioInterface)];
    const auto& footTransform = data.oMf[QuadrupedPinocchioMapping::getBodyId(frameDeclaration.legs[leg].tip, pinocchioInterface)];

    parameters_[leg] = switched_model::analytical_inverse_kinematics::LegInverseKinematicParameters(
        hipzTransform.translation(), 
        hipxTransform.translation() - hipzTransform.translation(),
        hipyTransform.translation() - hipxTransform.translation(),
        kneeTransform.translation() - hipyTransform.translation(),
        ankleyTransform.translation() - kneeTransform.translation(),
        anklexTransform.translation() - ankleyTransform.translation(),
        footTransform.translation() - anklexTransform.translation());                                   
  }
}

QuadrupedInverseKinematics* QuadrupedInverseKinematics::clone() const {
  return new QuadrupedInverseKinematics(*this);
}

switched_model::vector6_t QuadrupedInverseKinematics::getLimbJointPositionsFromPositionBaseToFootInBaseFrame(
    size_t footIndex, const switched_model::vector6_t& positionBaseToFootInBaseFrame) const {
  switched_model::vector6_t jointAngles(6);
  jointAngles = analyticalInverseKinematics(positionBaseToFootInBaseFrame, footIndex);
  return jointAngles;
}

switched_model::vector6_t QuadrupedInverseKinematics::getLimbVelocitiesFromFootVelocityRelativeToBaseInBaseFrame(
    size_t footIndex, const switched_model::vector6_t& footVelocityRelativeToBaseInBaseFrame, const joint_jacobian_block_t& jointJacobian,
    switched_model::scalar_t damping) const {
  // v = J * dq, (bottom 3 rows = translational part)

  switched_model::matrix6_t JTJ = jointJacobian.transpose() * jointJacobian;
  JTJ.diagonal().array() += damping;  // regularize

  return JTJ.ldlt().solve(jointJacobian.transpose() * footVelocityRelativeToBaseInBaseFrame);
}

switched_model::vector6_t QuadrupedInverseKinematics::analyticalInverseKinematics(
                                                          const switched_model::vector6_t& posOriBaseToTipInBaseFrame, size_t footIndex) const {

  switched_model::vector3_t posBaseToTipInBaseFrame, angBaseToTipInBaseFrame, posBaseToFootInBaseFrame;
  switched_model::matrix3_t rotationMatrixBaseToTipInBaseFrame, rotationMatrixBaseToFootInBaseFrame;
  switched_model::vector6_t legJoints;

  switched_model::vector_t linkLength(7);
  linkLength << - parameters_[footIndex].positionBaseToHipZInBaseFrame_.z(),
                parameters_[footIndex].positionBaseToHipZInBaseFrame_.y(),
              - parameters_[footIndex].positionHipZToHipXInBaseFrame_.z(),
                parameters_[footIndex].positionHipZToHipXInBaseFrame_.y(),
                parameters_[footIndex].positionHipXToHipYInBaseFrame_.y(),
              - parameters_[footIndex].positionHipYToKneeInBaseFrame_.z(),
              - parameters_[footIndex].positionKneeToAnkleYInBaseFrame_.z();

  posBaseToTipInBaseFrame = posOriBaseToTipInBaseFrame.head<3>();   // xyz position
  angBaseToTipInBaseFrame = posOriBaseToTipInBaseFrame.tail<3>();   // xyz Euler angles

  if(footIndex == 1){ // right leg transform to left leg
    posBaseToTipInBaseFrame(1) *= -1; // pos y
    angBaseToTipInBaseFrame(0) *= -1; // roll
    angBaseToTipInBaseFrame(2) *= -1; // yaw
    linkLength(1) *= -1;
    linkLength(3) *= -1;
    linkLength(4) *= -1;
  }

  rotationMatrixBaseToTipInBaseFrame = switched_model::rotationMatrixBaseToOrigin(angBaseToTipInBaseFrame); // here base is foot, origin is base, return b_o_f

  // original inverse kinematics computes foot to base, but here computes tip to base(pinocchio kinematics computes base to tip)
  // need to transform tip to foot 
  switched_model::vector3_t footToTipBias;
  footToTipBias = parameters_[footIndex].positionAnkleXToFootInBaseFrame_;
  rotationMatrixBaseToFootInBaseFrame = rotationMatrixBaseToTipInBaseFrame * Eigen::Matrix3d::Identity();
  posBaseToFootInBaseFrame = posBaseToTipInBaseFrame + rotationMatrixBaseToFootInBaseFrame * (-footToTipBias);

  // std::cout<<"posBaseToFootInBaseFrame: "<<posBaseToFootInBaseFrame.transpose()<<std::endl;
  // std::cout<<"rotationMatrixBaseToFootInBaseFrame: "<<rotationMatrixBaseToFootInBaseFrame<<std::endl;

  switched_model::scalar_t R1_1, R2_1, R3_1, R3_2, R3_3;
  R1_1 = rotationMatrixBaseToFootInBaseFrame(0, 0);
  R2_1 = rotationMatrixBaseToFootInBaseFrame(1, 0);
  R3_1 = rotationMatrixBaseToFootInBaseFrame(2, 0);
  R3_2 = rotationMatrixBaseToFootInBaseFrame(2, 1);
  R3_3 = rotationMatrixBaseToFootInBaseFrame(2, 2);

  std::vector<switched_model::scalar_t> q1s;
  if(R3_1 == 0){
    if(R1_1 != 0) q1s.push_back(atan(R2_1 / R1_1));
  }
  else{
    switched_model::scalar_t a_, b_, a, b, c, d, e, f, A, B, C, D, E;
    switched_model::vector_t u_coef(5);
    Eigen::VectorXcd u(4);

    a_ = posBaseToFootInBaseFrame(1) - linkLength(1)
        - (posBaseToFootInBaseFrame(2) + linkLength(0) + linkLength(2)) * R2_1 / R3_1;
    b_ = (posBaseToFootInBaseFrame(2) + linkLength(0) + linkLength(2)) * R1_1 / R3_1 - posBaseToFootInBaseFrame(0);

    a = squareTpl((linkLength(4) * R1_1 / R3_1)) - squareTpl(b_);
    b = squareTpl(linkLength(4) * R2_1 / R3_1) - squareTpl(a_);
    c = -2 * (squareTpl(linkLength(4)) * R1_1 * R2_1 / squareTpl(R3_1) + a_ * b_);
    d = 2 * linkLength(3) * a_;
    e = 2 * linkLength(3) * b_;
    f = squareTpl(linkLength(4)) - squareTpl(linkLength(3));

    A = b - d + f;
    B = 2 * e - 2 * c;
    C = 4 * a - 2 * b + 2 * f;
    D = 2 * c + 2 * e;
    E = b + d + f;

    u_coef << E, D, C, B, A;

    // this costs above 0.2ms
    Eigen::PolynomialSolver<switched_model::scalar_t, 4> solver(u_coef);
    u = solver.roots();
    for(int i = 0; i < u.size(); i++){
      if(u(i).imag() == 0){
        switched_model::scalar_t q1t = 2.0 * atan(u(i).real());
        if(-M_PI/2 < q1t && q1t < M_PI/2) q1s.push_back(q1t);
      }
    }
  }

  for(auto q1 : q1s){
    switched_model::scalar_t q4, q345;
    switched_model::scalar_t cos_q4, sin_q345, cos_q345, a, b, c;
    std::vector<switched_model::scalar_t> q2s, q3s, q345s, q5s, q6s;
    
    a = (squareTpl(posBaseToFootInBaseFrame(0)) + squareTpl(posBaseToFootInBaseFrame(1) - linkLength(1))
          + squareTpl(posBaseToFootInBaseFrame(2) + linkLength(0) + linkLength(2)) + squareTpl(linkLength(3))
          - 2 * linkLength(3) * ((posBaseToFootInBaseFrame(1) - linkLength(1)) * cos(q1) - posBaseToFootInBaseFrame(0) * sin(q1)));

    cos_q4 = (a - squareTpl(linkLength(4)) - squareTpl(linkLength(5)) - 
        squareTpl(linkLength(6))) / (2 * linkLength(5) * linkLength(6));
    if (cos_q4 > 1) continue;
    else q4 = acos(cos_q4);

    a = -linkLength(6) * sin(q4);
    b = -linkLength(6) * cos(q4) - linkLength(5);
    c = posBaseToFootInBaseFrame(0) * cos(q1) + (posBaseToFootInBaseFrame(1) - linkLength(1)) * sin(q1);
    q3s = transcendental_equation(a, b, c);

    a = (posBaseToFootInBaseFrame(1) - linkLength(1)) * cos(q1) - posBaseToFootInBaseFrame(0) * sin(q1) - linkLength(3);
    b = posBaseToFootInBaseFrame(2) + linkLength(0) + linkLength(2);
    c = linkLength(4);
    q2s = transcendental_equation(a, b, c);

    for(auto q2 : q2s){
      for(auto q3 : q3s){
        a = R3_2;
        b = -R3_3;
        c = sin(q2);
        q6s = transcendental_equation(a, b, c);

        sin_q345 = -R3_1 / cos(q2);
        cos_q345 = R1_1 * cos(q1) + R2_1 * sin(q1);
        q345 = atan2(sin_q345, cos_q345);
        if (-M_PI < q345 && q345 < 0) {q345s.push_back(q345); q345s.push_back(q345 + 2 * M_PI);}
        else q345s.push_back(q345);
        for(auto q345 : q345s) q5s.push_back(q345 - q3 - q4);

        for(auto q5 : q5s){
          for(auto q6 : q6s){                            
            legJoints << q1, q2, q3, q4, q5, q6;
            for(int i=0;i<legJoints.size();i++){
              if(legJoints(i)<-M_PI||legJoints(i)>M_PI){
                  legJoints(i) = std::atan2(sin(legJoints(i)), cos(legJoints(i)));
              }
            }
            if(correctSolution(legJoints, posBaseToTipInBaseFrame, angBaseToTipInBaseFrame, footIndex))
              return legJoints;
          }
        }
      }
    }
  }
  std::cout << "[QuadrupedInverseKinematics] posOriBaseToTipInBaseFrame: " << posOriBaseToTipInBaseFrame.transpose() << std::endl;
  std::cout << "[QuadrupedInverseKinematics] footIndex: " << footIndex << std::endl;
  legJoints.setZero();
  return legJoints;
  // throw std::runtime_error("[QuadrupedInverseKinematics] No Valid Solution for Wukong Analytical Inverse Kinematics");
}

std::vector<switched_model::scalar_t> QuadrupedInverseKinematics::transcendental_equation(switched_model::scalar_t a, switched_model::scalar_t b, switched_model::scalar_t c) const{
  std::vector<switched_model::scalar_t> x;
  switched_model::scalar_t x1, x2;
  bool flag1, flag2;
  if ((a + c) != 0){
    x1 = 2 * atan((b + sqrt(squareTpl(b)+ squareTpl(a)- squareTpl(c))) / (a + c));
    x2 = 2 * atan((b - sqrt(squareTpl(b)+ squareTpl(a)- squareTpl(c))) / (a + c));
    flag1 = (- M_PI / 2 < x1) && (x1 < M_PI / 2);
    flag2 = (- M_PI / 2 < x2) && (x2 < M_PI / 2);
    if (flag1 && !flag2) x.push_back(x1);
    else if(!flag1 && flag2) x.push_back(x2);
    else {
      x.push_back(x1);
      x.push_back(x2);
      // std::cout<<("[QuadrupedInverseKinematics] transcendental equation has two results\n");
    }
  }
  else{
      if (b != 0)  x.push_back(2 * atan((c - a) / (2 * b)));
      else x.push_back(M_PI); // x = - M_PI
  }
  return x;
}

std::pair<switched_model::vector3_t, switched_model::vector3_t> QuadrupedInverseKinematics::getTipPositionOrientationInBaseFrame(switched_model::vector6_t& legJoints, size_t footIndex) const {
  auto data = pinocchioInterface_.getData();
  const auto& model = pinocchioInterface_.getModel();

  switched_model::joint_coordinate_t generalizedConfiguration(switched_model::joint_coordinate_t::Zero());
  generalizedConfiguration.segment<6>(6*footIndex) = legJoints;
  pinocchio::forwardKinematics(model, data, generalizedConfiguration);
  pinocchio::updateFramePlacements(model, data);

  if (frameDeclaration_.legs[footIndex].joints.size() != 6) throw std::runtime_error("[QuadrupedInverseKinematics] analytical inverse kinematics only valid for 6 joints per leg");
  const auto& tipTransform = 
    data.oMf[QuadrupedPinocchioMapping::getBodyId(frameDeclaration_.legs[footIndex].tip, pinocchioInterface_)];

  return std::make_pair(tipTransform.translation(), tipTransform.rotation().eulerAngles(0, 1, 2));
}

bool QuadrupedInverseKinematics::correctSolution(switched_model::vector6_t solution, switched_model::vector3_t pos, switched_model::vector3_t xyz, size_t footIndex) const {
  switched_model::vector3_t solutionPosition;
  switched_model::vector3_t solutionOrientationXYZ;
  
  if(footIndex == 1){ // back to its origin value
    pos(1) *= -1; // pos y
    xyz(0) *= -1; // roll
    xyz(2) *= -1; // yaw
  }

  std::tie(solutionPosition, solutionOrientationXYZ) = getTipPositionOrientationInBaseFrame(solution, footIndex);
  ocs2::makeEulerAnglesUnique(solutionOrientationXYZ);
  bool flag1 = ((pos-solutionPosition).norm() < 0.1);
  bool flag2 = ((xyz-solutionOrientationXYZ).norm() < 0.1);
  // std::cout << "solution: " <<solution.transpose()<<std::endl;
  // std::cout<<"originalPosition: "<<pos.transpose()<<std::endl;
  // std::cout<<"originalOrientationZYX: "<<zyx.transpose()<<std::endl;
  // std::cout<<"solutionPosition: "<<solutionPosition.transpose()<<std::endl;
  // std::cout<<"solutionOrientationZYX: "<<solutionOrientationZYX.transpose()<<std::endl;
  // std::cout<<"flag1: "<<flag1<<std::endl;
  // std::cout<<"flag2: "<<flag2<<std::endl;
  return (flag1 && flag2);
}

bool QuadrupedInverseKinematics::checkKinematicsFeasibility(switched_model::vector6_t positionBaseToFootInBaseFrame, size_t footIndex) const{
  switched_model::vector6_t IKsolution;
  IKsolution = analyticalInverseKinematics(positionBaseToFootInBaseFrame, footIndex);
  if(IKsolution.norm()<0.1) return false;
  else return true;
}
}  // namespace anymal