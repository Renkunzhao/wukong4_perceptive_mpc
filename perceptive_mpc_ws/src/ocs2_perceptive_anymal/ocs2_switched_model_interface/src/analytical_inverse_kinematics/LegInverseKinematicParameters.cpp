#include "ocs2_switched_model_interface/analytical_inverse_kinematics/LegInverseKinematicParameters.h"

namespace switched_model {
namespace analytical_inverse_kinematics {

LegInverseKinematicParameters::LegInverseKinematicParameters(const Eigen::Vector3d& positionBaseToHipZInBaseFrame,
                                                             const Eigen::Vector3d& positionHipZToHipXInBaseFrame, 
                                                             const Eigen::Vector3d& positionHipXToHipYInBaseFrame,
                                                             const Eigen::Vector3d& positionHipYToKneeInBaseFrame, 
                                                             const Eigen::Vector3d& positionKneeToAnkleYInBaseFrame, 
                                                             const Eigen::Vector3d& positionAnkleYToAnkleXInBaseFrame,
                                                             const Eigen::Vector3d& positionAnkleXToFootInBaseFrame)
    : positionBaseToHipZInBaseFrame_(positionBaseToHipZInBaseFrame),
      positionHipZToHipXInBaseFrame_(positionHipZToHipXInBaseFrame),
      positionHipXToHipYInBaseFrame_(positionHipXToHipYInBaseFrame),
      positionHipYToKneeInBaseFrame_(positionHipYToKneeInBaseFrame),
      positionKneeToAnkleYInBaseFrame_(positionKneeToAnkleYInBaseFrame),
      positionAnkleYToAnkleXInBaseFrame_(positionAnkleYToAnkleXInBaseFrame),
      positionAnkleXToFootInBaseFrame_(positionAnkleXToFootInBaseFrame) {
}

}  // namespace analytical_inverse_kinematics
}  // namespace switched_model