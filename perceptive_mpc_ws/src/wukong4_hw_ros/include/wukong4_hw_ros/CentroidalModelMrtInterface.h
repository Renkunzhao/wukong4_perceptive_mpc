/*
 * CentroidalModelInterface.h
 *
 *  Created on: 2024-5-19
 *      Author: Ren kunzhao
 */

#pragma once

#include <vector>

#include <ros/node_handle.h>

#include <ocs2_oc/rollout/RolloutBase.h>

#include <ocs2_robotic_tools/common/RotationTransforms.h>

#include <ocs2_centroidal_model/CentroidalModelInfo.h>
#include <ocs2_centroidal_model/CentroidalModelRbdConversions.h>
#include <ocs2_centroidal_model/CentroidalModelPinocchioMapping.h>
#include <ocs2_pinocchio_interface/PinocchioInterface.h>
#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematics.h>

#include <ocs2_ros_interfaces/mrt/DummyObserver.h>

namespace CentroidalModel {

using namespace std;
using namespace Eigen;
using namespace ocs2;

class CentroidalModelMrtInterface{

public:
    CentroidalModelMrtInterface(ros::NodeHandle& nodeHandle){nodeHandle.getParam("/mrtFile", mrtFile_);}

    virtual const RolloutBase& getRollout() const = 0;
    virtual vector<bool> getContactFlags(size_t mode) = 0;
    virtual size_t getContactMode(vector<bool> contactFlags) = 0;
    virtual SystemObservation getInitObs(const scalar_t& time, const vector_t& rbdState) = 0;

    /**
    * @brief convert rbdstate from LKF or cheat estimator to model state and input in currentObs
    * @param[in] rbdState 
    * @param[out] [state, input]
    * @author Ren kunzhao
    * @note force and wrench in input are not included in rbdstate, so they will be set zero
    */
    virtual std::pair<vector_t, vector_t> rbdStateToStateInput(const vector_t& rbdState) = 0;

    /**
    * @brief compute torque according to state and input
    * @param[in] [state, input]
    * @param[in] desiredJointAccelerations 
    * @param[in] measuredRbdState 
    * @return joint torque calculated by CentroidalModelRbdConversions::computeRbdTorqueFromCentroidalModelPD
    * @author Ren kunzhao
    * @note this function calculate joint torque by inverse dynamic, should by replaced by wbc
    */
    virtual vector_t inputToTorque( const vector_t& desiredState, const vector_t& desiredInput,
                                    const vector_t& desiredJointAccelerations,
                                    const vector_t& measuredRbdState) = 0;

    const CentroidalModelInfo& getCentroidalModelInfo() const {return centroidalModelInfo_;};
    PinocchioInterface getPinocchioInterface() const {return *pinocchioInterfacePtr_;};
    const PinocchioEndEffectorKinematics& getPinocchioEndEffectorKinematics() const {return *(eeKinematics_->clone());};

    vector<shared_ptr<DummyObserver>> getDummyObserverPtrVector() {return observers_;}

    /**
    * @brief reorder joint from wukong4_hw to rbd
    * @param[in] jointVec[pos vel torque] in wukong4_hw order 
    * @return jointVec[pos vel torque] in rbd order 
    * @author Ren kunzhao
    * @note by now, rbd doesn't have arm and wrist, so this func just swap left and right leg
    */
    Eigen::VectorXd jointOrderHwToRbd (const Eigen::VectorXd vec) const{
        if (vec.size() != 12) {
            throw invalid_argument("Input vector must have size 12");
        }

        Eigen::VectorXd swapped_vec(12);
        swapped_vec << vec.tail(6), vec.head(6);

        return swapped_vec;
    }

    /**
    * @brief reorder joint from rbd to wukong4_hw
    * @param[in] jointVec[pos vel torque] in rbd order 
    * @return jointVec[pos vel torque] in wukong4_hw order 
    * @author Ren kunzhao
    * @note by now, rbd doesn't have arm and wrist, so this func just swap left and right leg
    */
    Eigen::VectorXd jointOrderRbdToHw (const Eigen::VectorXd vec) const{
        if (vec.size() != 12) {
            throw invalid_argument("Input vector must have size 12");
        }

        Eigen::VectorXd swapped_vec(12);
        swapped_vec << vec.tail(6), vec.head(6);

        return swapped_vec;
    }
    
    vector_t raisimStateToRbdState(const vector_t& gc, const vector_t& gv) {
        auto gvDim = getCentroidalModelInfo().generalizedCoordinatesNum;

        // get continuous orientation
        const Eigen::Quaterniond quaternion(gc(3), gc(4), gc(5), gc(6));
        Eigen::Vector3d orientation = quaternion.toRotationMatrix().eulerAngles(2, 1, 0);
        ocs2::makeEulerAnglesUnique(orientation);
        const auto yaw = moduloAngleWithReference(orientation[0], rbdEulerZyx_[0]);
        rbdEulerZyx_ << yaw, orientation[1], orientation[2];

        // convert to RBD state
        vector_t rbdState(gvDim*2);
        rbdState << rbdEulerZyx_, gc.head<3>(), jointOrderHwToRbd(gc.tail<12>()),
                    gv.segment<3>(3), gv.head<3>(), jointOrderHwToRbd(gv.tail<12>());

        return rbdState;
    };

protected:
    std::unique_ptr<PinocchioInterface> pinocchioInterfacePtr_;
    CentroidalModelInfo centroidalModelInfo_;
    std::unique_ptr<PinocchioEndEffectorKinematics> eeKinematics_;
    std::unique_ptr<CentroidalModelRbdConversions> rbdConversions_;
    mutable std::mutex rbdMutex_; // for rbdConversions_
    std::string mrtFile_, rbdFieldName_ = "mrt.rbd_conversion";

    vector<shared_ptr<DummyObserver>> observers_;
    

    Vector3d rbdEulerZyx_ = Vector3d::Zero();
};

} // namespace CentroidalModel
