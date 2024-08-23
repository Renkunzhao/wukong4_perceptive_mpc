#pragma once

#include <ocs2_core/constraint/StateConstraint.h>

#include <ocs2_switched_model_interface/logic/SwitchedModelModeScheduleManager.h>

namespace switched_model {

/**
 * Implements the constraint that the z axis of the foot, must be surface normal for a foot in contact:
 *
 * footZAxis + k * n = 0
 *
 * Uses the precomputed foot z axis.
 */
class EndEffectorOrientationConstraint final : public ocs2::StateConstraint {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  EndEffectorOrientationConstraint(int legNumber, const SwitchedModelModeScheduleManager& modeScheduleManager);

  ~EndEffectorOrientationConstraint() override = default;

  EndEffectorOrientationConstraint* clone() const override;

  bool isActive(scalar_t time) const override;

  size_t getNumConstraints(scalar_t time) const override;

  vector_t getValue(scalar_t time, const vector_t& state, const ocs2::PreComputation& preComp) const override;

  VectorFunctionLinearApproximation getLinearApproximation(scalar_t time, const vector_t& state,
                                                           const ocs2::PreComputation& preComp) const override;

 private:
  EndEffectorOrientationConstraint(const EndEffectorOrientationConstraint& rhs) = default;

  int legNumber_;
  const SwitchedModelModeScheduleManager* modeScheduleManager_;
};
}  // namespace switched_model
