
#include "ocs2_anymal_models/QuadrupedInverseKinematics.h"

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
    QuadrupedInverseKinematics* inKin = new QuadrupedInverseKinematics(frameDeclaration, pinocchioInterface);

    auto data = pinocchioInterface.getData();
    const auto& model = pinocchioInterface.getModel();
    switched_model::joint_coordinate_t zeroConfiguration(switched_model::joint_coordinate_t::Zero());
    pinocchio::forwardKinematics(model, data, zeroConfiguration);
    pinocchio::updateFramePlacements(model, data);

    switched_model::vector6_t jointpos;
    switched_model::vector6_t positionBaseToFootInBaseFrame;
    jointpos.setZero();
    positionBaseToFootInBaseFrame.setZero();

    // random jointpos range 0-pi for knee, -pi/2~pi/2 for others
    Eigen::VectorXd randomVector = Eigen::VectorXd::Random(6);
    randomVector = randomVector * M_PI/2;
    randomVector(3) += M_PI/2;
    // jointpos = randomVector;

    // q345 > pi/2 but asin belong to -pi/2 ~ pi/2
    // jointpos << 
    //         0.92342552,
    //         0.82077947,
    //         0.84482956,
    //         0.33906873,
    //         0.92390895,
    //         0.97871236;

    // transcendental equation for q6 has two results
    jointpos << 
            0.53792807,
            0.94187478,
            0.05231418,
            0.85154069,
            0.89718488,
            0.80790331;

    switched_model::vector3_t kinePosition;
    switched_model::vector3_t kineOrientationXYZ;

    std::tie(kinePosition, kineOrientationXYZ) = inKin->getTipPositionOrientationInBaseFrame(jointpos, 0);
    positionBaseToFootInBaseFrame.head<3>() = kinePosition;
    positionBaseToFootInBaseFrame.tail<3>() = kineOrientationXYZ;
    // std::cout<<"[test] pinocchio kinematics for joint pos:"<<jointpos.transpose()<<std::endl;
    // std::cout<<"[test] kinePosition:"<<kinePosition.transpose()<<std::endl;
    // std::cout<<"[test] kineOrientationZYX:"<<kineOrientationZYX.transpose()<<std::endl;
    positionBaseToFootInBaseFrame << 0.035,    0.1187,    -0.6,  0,  0, 0;
    switched_model::vector6_t inKinSolution;
    inKinSolution = inKin->analyticalInverseKinematics(positionBaseToFootInBaseFrame, 0);
    std::cout<<"[test] inverse kinematics jointpos:"<<inKinSolution.transpose()<<std::endl;
    return 0;
}

// base height 0.6: 0.0, 0.0, -0.878902, 1.59093, -0.712031, 0.0
// base heigtht 0.73: 0.0, 0.0, -0.4791, 0.83075, -0.35165, 0.0