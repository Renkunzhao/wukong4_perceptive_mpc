//
// Created by rgrandia on 02.08.22.
//

#pragma once

#include <ocs2_switched_model_interface/core/InverseKinematicsModelBase.h>

#include <ocs2_switched_model_interface/analytical_inverse_kinematics/LegInverseKinematicParameters.h>

#include <ocs2_pinocchio_interface/PinocchioInterface.h>

#include "ocs2_anymal_models/QuadrupedPinocchioMapping.h"

namespace anymal {

class QuadrupedInverseKinematics final : public switched_model::InverseKinematicsModelBase {
 public:
  QuadrupedInverseKinematics(const FrameDeclaration& frameDeclaration, const ocs2::PinocchioInterface& pinocchioInterface);

  ~QuadrupedInverseKinematics() override = default;

  QuadrupedInverseKinematics* clone() const override;

  switched_model::vector6_t getLimbJointPositionsFromPositionBaseToFootInBaseFrame(
      size_t footIndex, const switched_model::vector6_t& positionBaseToFootInBaseFrame) const override;

  switched_model::vector6_t getLimbVelocitiesFromFootVelocityRelativeToBaseInBaseFrame(
      size_t footIndex, const switched_model::vector6_t& footVelocityRelativeToBaseInBaseFrame,
      const joint_jacobian_block_t& jointJacobian, switched_model::scalar_t damping) const override;

  switched_model::vector6_t analyticalInverseKinematics(const switched_model::vector6_t& posOriBaseToTipInBaseFrame, size_t footIndex) const;

  std::vector<switched_model::scalar_t> transcendental_equation(switched_model::scalar_t a, switched_model::scalar_t b, switched_model::scalar_t c) const;

  template <typename SCALAR_T>
  SCALAR_T squareTpl(SCALAR_T x) const {
      return x * x;
  };

  std::pair<switched_model::vector3_t, switched_model::vector3_t> getTipPositionOrientationInBaseFrame(switched_model::vector6_t& legJoints, size_t footIndex) const;
  
  bool correctSolution(switched_model::vector6_t solution, switched_model::vector3_t pos, switched_model::vector3_t zyx, size_t footIndex) const;
  
  bool checkKinematicsFeasibility(switched_model::vector6_t positionBaseToFootInBaseFrame, size_t footIndex) const;
  
 private:
  QuadrupedInverseKinematics(const QuadrupedInverseKinematics& other) = default;
  ocs2::PinocchioInterface pinocchioInterface_;
  FrameDeclaration frameDeclaration_;
  switched_model::feet_array_t<switched_model::analytical_inverse_kinematics::LegInverseKinematicParameters> parameters_;

};

};  // namespace anymal