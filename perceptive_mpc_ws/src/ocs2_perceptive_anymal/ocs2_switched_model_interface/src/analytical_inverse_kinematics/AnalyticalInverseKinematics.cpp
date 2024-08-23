#include "ocs2_switched_model_interface/analytical_inverse_kinematics/AnalyticalInverseKinematics.h"

namespace switched_model {
namespace analytical_inverse_kinematics {

void getLimbJointPositionsFromPositionBaseToFootInBaseFrame(Eigen::VectorXd& legJoints,
                                                            const Eigen::VectorXd& positionBaseToFootInBaseFrame,
                                                            const LegInverseKinematicParameters& parameters, size_t limb) {
  double x, y, z, R1_1, R2_1, R3_1, R3_2, R3_3;
  x = positionBaseToFootInBaseFrame[0];
  y = positionBaseToFootInBaseFrame[1];
  z = positionBaseToFootInBaseFrame[2];

  
}

// solve a * cos(x) + b * sin(x) = c


}  // namespace analytical_inverse_kinematics
}  // namespace switched_model
