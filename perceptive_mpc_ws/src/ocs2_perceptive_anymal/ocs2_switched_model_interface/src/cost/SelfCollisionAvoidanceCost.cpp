//
// Created by rgrandia on 26.06.20.
//

#include "ocs2_switched_model_interface/cost/SelfCollisionAvoidanceCost.h"

#include "ocs2_switched_model_interface/core/SwitchedModelPrecomputation.h"
#include "ocs2_switched_model_interface/cost/LinearStateInequalitySoftconstraint.h"

namespace switched_model {

SelfCollisionAvoidanceCost::SelfCollisionAvoidanceCost(ocs2::RelaxedBarrierPenalty::Config settings, scalar_t distanceBoundry)
    : polygonPenalty_(new ocs2::RelaxedBarrierPenalty(settings)), distanceBoundry_(distanceBoundry) {}

SelfCollisionAvoidanceCost::SelfCollisionAvoidanceCost(const SelfCollisionAvoidanceCost& rhs) : polygonPenalty_(rhs.polygonPenalty_->clone()), distanceBoundry_(rhs.distanceBoundry_) {}

SelfCollisionAvoidanceCost* SelfCollisionAvoidanceCost::clone() const {
  return new SelfCollisionAvoidanceCost(*this);
}

scalar_t SelfCollisionAvoidanceCost::getValue(scalar_t time, const vector_t& state, const ocs2::TargetTrajectories& targetTrajectories,
                                     const ocs2::PreComputation& preComp) const {
  const auto& switchedModelPreComp = ocs2::cast<SwitchedModelPreComputation>(preComp);

  scalar_t cost(0.0);
  feet_array_t<vector3_t> feetPositionsInOrigin;
  for (int leg = 0; leg < NUM_CONTACT_POINTS; ++leg) {
    feetPositionsInOrigin[leg] = switchedModelPreComp.footPositionInOriginFrame(leg);
  }

  scalar_t h = (feetPositionsInOrigin[0] - feetPositionsInOrigin[1]).norm() - distanceBoundry_;
  cost = polygonPenalty_->getValue(time, h);
  return cost;
}

ScalarFunctionQuadraticApproximation SelfCollisionAvoidanceCost::getQuadraticApproximation(scalar_t time, const vector_t& state,
                                                                                  const ocs2::TargetTrajectories& targetTrajectories,
                                                                                  const ocs2::PreComputation& preComp) const {
  const auto& switchedModelPreComp = ocs2::cast<SwitchedModelPreComputation>(preComp);

  ScalarFunctionQuadraticApproximation cost;
  cost.f = 0.0;
  cost.dfdx = vector_t::Zero(STATE_DIM);
  cost.dfdxx = matrix_t::Zero(STATE_DIM, STATE_DIM);

  feet_array_t<vector3_t> feetPositionsInOrigin;
  feet_array_t<Eigen::Matrix<scalar_t, 3, STATE_DIM>> feetPositionsInOriginDerivative;
  for (int leg = 0; leg < NUM_CONTACT_POINTS; ++leg) {
        feetPositionsInOrigin[leg] = switchedModelPreComp.footPositionInOriginFrame(leg);
        feetPositionsInOriginDerivative[leg] = switchedModelPreComp.footPositionInOriginFrameStateDerivative(leg);
  }
  vector3_t normalVector = (feetPositionsInOrigin[0] - feetPositionsInOrigin[1]) / (feetPositionsInOrigin[0] - feetPositionsInOrigin[1]).norm();
  
  scalar_t h = (feetPositionsInOrigin[0] - feetPositionsInOrigin[1]).norm() - distanceBoundry_;
  const scalar_t penaltyValue = polygonPenalty_->getValue(time, h);
  const scalar_t penaltyDerivative = polygonPenalty_->getDerivative(time, h);
  const scalar_t penaltySecondDerivative = polygonPenalty_->getSecondDerivative(time, h);
  const state_vector_t dhdx = (normalVector.transpose() * (feetPositionsInOriginDerivative[0] - feetPositionsInOriginDerivative[1])).transpose();

  cost.f += h;
  cost.dfdx += penaltyDerivative * dhdx;
  cost.dfdxx += dhdx * penaltySecondDerivative * dhdx.transpose();
  return cost;
}

}  // namespace switched_model
