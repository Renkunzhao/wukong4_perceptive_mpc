#pragma once

#include <Eigen/Core>

using namespace Eigen;

namespace switched_model {
namespace analytical_inverse_kinematics {

/**
 * Contains the relative positions of base, hipz, hipx, hipy, knee, ankley, anklex, and foot in the zero configuration.
 * From there it derives constant parameters for the analytical inverse kinematics computation.
 */
class LegInverseKinematicParameters {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  LegInverseKinematicParameters() = default;

  // Construct these parameters with the robot configuration at all 0.0 joint angles
  LegInverseKinematicParameters(const Eigen::Vector3d& positionBaseToHipZInBaseFrame, const Eigen::Vector3d& positionHipZToHipXInBaseFrame, const Eigen::Vector3d& positionHipXToHipYInBaseFrame,
                                const Eigen::Vector3d& positionHipYToKneeInBaseFrame, 
                                const Eigen::Vector3d& positionKneeToAnkleYInBaseFrame, const Eigen::Vector3d& positionAnkleYToAnkleXInBaseFrame,
                                const Eigen::Vector3d& positionAnkleXToFootInBaseFrame);

  // Zero configuration
  Eigen::Vector3d positionBaseToHipZInBaseFrame_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d positionHipZToHipXInBaseFrame_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d positionHipXToHipYInBaseFrame_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d positionKneeToAnkleYInBaseFrame_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d positionAnkleYToAnkleXInBaseFrame_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d positionHipYToKneeInBaseFrame_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d positionAnkleXToFootInBaseFrame_{Eigen::Vector3d::Zero()}; 
  
};

}  // namespace analytical_inverse_kinematics
}  // namespace switched_model
