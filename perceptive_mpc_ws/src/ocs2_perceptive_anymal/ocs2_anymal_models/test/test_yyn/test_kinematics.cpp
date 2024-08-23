
#include "ocs2_anymal_models/QuadrupedKinematics.h"

// Pinocchio
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <ocs2_switched_model_interface/core/Rotations.h>
#include <Eigen/Geometry>
#include <unsupported/Eigen/Polynomials>
#include <ocs2_pinocchio_interface/urdf.h>

#include <ros/package.h>

using namespace anymal;

int main(){
    std::string urdf = ros::package::getPath("wukong4_description") + "/urdf/wukong4.urdf";
    FrameDeclaration frameDeclaration = frameDeclarationFromFile(ros::package::getPath("ocs2_anymal_mpc") +"/config/c_series/frame_declaration.info");
    ocs2::PinocchioInterface pinocchioInterface = ocs2::getPinocchioInterfaceFromUrdfFile(urdf);
    QuadrupedKinematics* kin= new QuadrupedKinematics(frameDeclaration, pinocchioInterface);

    ocs2::vector_t initJoint_left(6), initJoint_right(6);
    initJoint_left<< 0.0, 0.0, -0.4791, 0.83075, -0.35165, 0.0;
    initJoint_right<< 0.0, 0.0, -0.4791, 0.83075, -0.35165, 0.0;

    Eigen::Matrix<double, 6, 6> jacobian_left, jacobian_right;
    jacobian_left = kin->baseToFootJacobianBlockInBaseFrame(0, initJoint_left);
    std::cout<<"jacobian_left"<<jacobian_left<<std::endl;

    ocs2::vector_t footpos(3);
    footpos = kin->positionBaseToFootInBaseFrame(0, initJoint_left);
    std::cout<<"footpos"<<footpos.transpose()<<std::endl;
    return 0;
}

