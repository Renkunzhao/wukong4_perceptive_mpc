#pragma once

#include "ocs2_switched_model_interface/analytical_inverse_kinematics/LegInverseKinematicParameters.h"

namespace switched_model {
namespace analytical_inverse_kinematics {

/**
 * Computes the inverse kinematics for a single leg given the position in base frame
 * @param legJoints : will be filled with the resulting [ Hip_Z Hip_X Hip_Y Knee Ankle_Y Ankle_X ] joint angles
 * @param positionBaseToFootInBaseFrame : position of the foot in base frame to compute the IK for.
 * @param parameters : precomputed inverse kinematics parameters
 * @param limb : limb number in {L = 0, R}
 */
void getLimbJointPositionsFromPositionBaseToFootInBaseFrame(Eigen::VectorXd& legJoints,
                                                            const Eigen::VectorXd& positionBaseToFootInBaseFrame,
                                                            const LegInverseKinematicParameters& parameters, size_t limb);

}  // namespace analytical_inverse_kinematics
}  // namespace switched_model
