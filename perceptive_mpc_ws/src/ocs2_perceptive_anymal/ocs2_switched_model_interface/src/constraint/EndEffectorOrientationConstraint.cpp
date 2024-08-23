//
// Created by rgrandia on 05.07.21.
//

#include "ocs2_switched_model_interface/constraint/EndEffectorOrientationConstraint.h"

#include "ocs2_switched_model_interface/core/SwitchedModelPrecomputation.h"

namespace switched_model {

EndEffectorOrientationConstraint::EndEffectorOrientationConstraint(int legNumber, const SwitchedModelModeScheduleManager& modeScheduleManager)
    : StateConstraint(ocs2::ConstraintOrder::Linear), legNumber_(legNumber), modeScheduleManager_(&modeScheduleManager) {}

EndEffectorOrientationConstraint* EndEffectorOrientationConstraint::clone() const {
  return new EndEffectorOrientationConstraint(*this);
};

bool EndEffectorOrientationConstraint::isActive(scalar_t time) const {
  // return modeScheduleManager_->getContactFlags(time)[legNumber_];
  return true;
}

size_t EndEffectorOrientationConstraint::getNumConstraints(scalar_t time) const {
  return 3;
  // return STATE_DIM;
}

vector_t EndEffectorOrientationConstraint::getValue(scalar_t time, const vector_t& state, const ocs2::PreComputation& preComp) const {
  const auto& switchedModelPreComp = ocs2::cast<SwitchedModelPreComputation>(preComp);
  const auto& surfaceNormal = switchedModelPreComp.getSurfaceNormalInOriginFrame(legNumber_).normalized();

  const auto& o_footZAxis = switchedModelPreComp.footZAxisInOriginFrame(legNumber_);
  return o_footZAxis - surfaceNormal;
  // return state;
}

VectorFunctionLinearApproximation EndEffectorOrientationConstraint::getLinearApproximation(scalar_t time, const vector_t& state,
                                                                                        const ocs2::PreComputation& preComp) const {
  const auto& switchedModelPreComp = ocs2::cast<SwitchedModelPreComputation>(preComp);
  const auto& surfaceNormal = switchedModelPreComp.getSurfaceNormalInOriginFrame(legNumber_).normalized();

  const auto& o_footZAxis = switchedModelPreComp.footZAxisInOriginFrame(legNumber_);
  const auto& o_footZAxisDerivative = switchedModelPreComp.footZAxisInOriginFrameDerivative(legNumber_);

  // std::cout << "surfaceNormal: " << surfaceNormal.transpose() << std::endl;
  // std::cout << "o_footZAxis:   " << o_footZAxis.transpose() << std::endl;

  VectorFunctionLinearApproximation constraint;
  constraint.f.noalias() = o_footZAxis - surfaceNormal;
  constraint.dfdx.noalias() = o_footZAxisDerivative;
  return constraint;

  // VectorFunctionLinearApproximation constraint;
  // constraint.f.noalias() = state;
  // constraint.dfdx.noalias() = matrix_t::Identity(STATE_DIM, STATE_DIM);
  // return constraint;
}

}  // namespace switched_model