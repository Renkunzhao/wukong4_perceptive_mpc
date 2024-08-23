//
// Created by rgrandia on 05.07.21.
//

#include "ocs2_switched_model_interface/constraint/ZeroWrenchConstraint.h"

namespace switched_model {

ZeroWrenchConstraint::ZeroWrenchConstraint(int legNumber, const SwitchedModelModeScheduleManager& modeScheduleManager)
    : ocs2::StateInputConstraint(ocs2::ConstraintOrder::Linear),
      legStartIdx_(3*NUM_3Dof_CONTACT_POINTS + 6*legNumber),
      legNumber_(legNumber),
      modeScheduleManager_(&modeScheduleManager) {}

ZeroWrenchConstraint* ZeroWrenchConstraint::clone() const {
  return new ZeroWrenchConstraint(*this);
}

bool ZeroWrenchConstraint::isActive(scalar_t time) const {
  return !modeScheduleManager_->getContactFlags(time)[legNumber_];
}

size_t ZeroWrenchConstraint::getNumConstraints(scalar_t time) const {
  return 6;
};

vector_t ZeroWrenchConstraint::getValue(scalar_t time, const vector_t& state, const vector_t& input,
                                       const ocs2::PreComputation& preComp) const {
  return input.segment(legStartIdx_, 6);
};

VectorFunctionLinearApproximation ZeroWrenchConstraint::getLinearApproximation(scalar_t time, const vector_t& state, const vector_t& input,
                                                                              const ocs2::PreComputation& preComp) const {
  VectorFunctionLinearApproximation linearApproximation;
  linearApproximation.f = input.segment(legStartIdx_, 6);
  linearApproximation.dfdx.setZero(6, state.rows());
  linearApproximation.dfdu.setZero(6, input.rows());
  linearApproximation.dfdu.block<6, 6>(0, legStartIdx_).setIdentity();
  return linearApproximation;
}

}  // namespace switched_model