/*
 * PerceptiveMrtInterface.h
 *
 *  Created on: 2024-5-22
 *      Author: Ren kunzhao
 */

#pragma once

#include <pinocchio/fwd.hpp>  // this must be include first; otherwise boost-container-limits https://github.com/stack-of-tasks/pinocchio/issues/969

#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/frames.hpp>

#include <ocs2_core/misc/Benchmark.h>

#include <ocs2_centroidal_model/FactoryFunctions.h>
#include <ocs2_centroidal_model/AccessHelperFunctions.h>
#include <ocs2_centroidal_model/ModelHelperFunctions.h>

#include <wukong4_hw_ros/CentroidalModelMrtInterface.h>

#include <ocs2_switched_model_interface/core/Rotations.h>
#include <ocs2_switched_model_interface/core/MotionPhaseDefinition.h>
#include <ocs2_switched_model_interface/dynamics/ComKinoDynamicsParameters.h>
#include <ocs2_switched_model_interface/dynamics/ComKinoSystemDynamicsAd.h>

#include <ocs2_quadruped_interface/QuadrupedLogger.h>
#include <ocs2_quadruped_interface/QuadrupedVisualizer.h>

#include <ocs2_anymal_models/QuadrupedCom.h>

#include <ocs2_anymal_mpc/AnymalInterface.h>


namespace CentroidalModel {

class PerceptiveMrtInterface: public CentroidalModelMrtInterface{
    using Vector6d = Eigen::Matrix<double, 6, 1>;

public:
    PerceptiveMrtInterface(ros::NodeHandle& nodeHandle): CentroidalModelMrtInterface(nodeHandle){
        std::string configFile, urdfFile, urdfString;
        nodeHandle.getParam("/urdfFile", urdfFile);
        nodeHandle.getParam("/ocs2_anymal_description", urdfString);
        nodeHandle.getParam("/config_name", configFile);

        switchedModelInterface_ = std::move(anymal::getAnymalInterface(urdfString, anymal::getConfigFolder(configFile)));

        // Visualization
        auto visualizer = std::make_shared<switched_model::QuadrupedVisualizer>(
            switchedModelInterface_->getKinematicModel(), switchedModelInterface_->getJointNames(), switchedModelInterface_->getBaseName(), nodeHandle);
        observers_.push_back(visualizer);

        // Logging
        // std::string logFileName = "/tmp/ocs2/Wukong4PerceptiveMrtNodeLog.txt";
        // auto logger = std::make_shared<switched_model::QuadrupedLogger>(logFileName, switchedModelInterface_->getKinematicModel(),
        //                                                                 switchedModelInterface_->getComModel());
        // observers_.push_back(logger);

        pinocchioInterfacePtr_.reset(new PinocchioInterface(centroidal_model::createPinocchioInterface(urdfFile, jointNames_)));

        const auto& model = pinocchioInterfacePtr_->getModel();
        for(const auto& name : model.names) std::cout << "[PinocchioInterface] " << name << std::endl;

        centroidalModelInfo_ = centroidal_model::createCentroidalModelInfo(
            *pinocchioInterfacePtr_, CentroidalModelType::FullCentroidalDynamics,
            switchedModelInterface_->getInitialState().tail<switched_model::JOINT_COORDINATE_SIZE>(), 
            contactNames3DoF_, contactNames6DoF_);

        CentroidalModelPinocchioMapping pinocchioMapping(centroidalModelInfo_);

        eeKinematics_ = std::make_unique<PinocchioEndEffectorKinematics>(*pinocchioInterfacePtr_, pinocchioMapping, contactNames6DoF_);

        rbdConversions_ = std::make_unique<CentroidalModelRbdConversions>(*pinocchioInterfacePtr_, centroidalModelInfo_);

        rbdConversions_->loadSettings(mrtFile_, rbdFieldName_, true);
    }

    const RolloutBase& getRollout() const override {return switchedModelInterface_->getRollout();};

    vector<bool> getContactFlags(size_t mode) override {
        auto contactFlags = switched_model::modeNumber2StanceLeg(mode);
        return std::vector<bool>(contactFlags.begin(), contactFlags.end());
    };

    size_t getContactMode(vector<bool> contactFlags) override{
        return switched_model::stanceLeg2ModeNumber(switched_model::contact_flag_t{contactFlags[0], contactFlags[1]});
    }
    
    SystemObservation getInitObs(const scalar_t& time, const vector_t& rbdState) override {
        ocs2::SystemObservation initSwitchedObs;
        initSwitchedObs.time = 0;
        initSwitchedObs.state = switchedModelInterface_->getInitialState();
        initSwitchedObs.input = vector_t::Zero(switched_model::INPUT_DIM);
        initSwitchedObs.mode = switched_model::ModeNumber::STANCE;
        return initSwitchedObs;
    };

    std::pair<vector_t, vector_t> rbdStateToStateInput(const vector_t& rbdState) override{
        std::lock_guard<std::mutex> lk(rbdMutex_);  
        auto state = computeSwitchedStateFromRbdModel(rbdState);

        auto info = getCentroidalModelInfo();
        vector_t input = vector_t::Zero(info.inputDim);
        input.tail(info.actuatedDofNum) = rbdState.tail(info.actuatedDofNum);

        // check conversion, this does not invole conversion between baseVel and comMomentum
        auto newRbdState = computeRbdStateFromSwitchedModel(state, input);
        if(!newRbdState.isApprox(rbdState)){
            // std::cout << "newRbdState: " << newRbdState.transpose() << std::endl;
            // std::cout << "rbdState:    " << rbdState.transpose() << std::endl;
        }

        return {state, input};
    }

    vector_t inputToTorque( const vector_t& desiredState, const vector_t& desiredInput,
                            const vector_t& desiredJointAccelerations,
                            const vector_t& measuredRbdState) override {
        std::lock_guard<std::mutex> lk(rbdMutex_);   
        SystemObservation centroidalSystemObs, switchedSystemObs;
        switchedSystemObs.state = desiredState;
        switchedSystemObs.input = desiredInput;
        centroidalSystemObs = obsSwitchedToCentroidal(switchedSystemObs);

        return rbdConversions_->computeRbdTorqueFromCentroidalModelPD(centroidalSystemObs.state, centroidalSystemObs.input,
                                                                    desiredJointAccelerations, measuredRbdState);
    }

private:
    std::unique_ptr<switched_model::QuadrupedInterface> switchedModelInterface_;
    std::string baseName_ = "SACRUM";
    std::vector<std::string> jointNames_{"Hip_Z_L", "Hip_X_L", "Hip_Y_L", "Knee_L", "Ankle_Y_L", "Ankle_X_L",
                                      "Hip_Z_R", "Hip_X_R", "Hip_Y_R", "Knee_R", "Ankle_Y_R", "Ankle_X_R"};
    std::vector<std::string> contactNames6DoF_{"TIPTOE_L", "TIPTOE_R"};
    std::vector<std::string> contactNames3DoF_{};

    Vector3d preEulerXyz_ = Vector3d::Zero();
    Vector3d preEulerZyx_ = Vector3d::Zero();

    /**
    * @brief convert ZYX euler angles in ocs2_centroidal_model to XYZ euler angles in switched_model, all euler angles here are Intrinsic Rotation
    * @param[in] eulerZyx ZYX-euler angles in order (yaw, pitch, roll)
    * @param[out] eulerXyz XYZ-euler angles in order (roll, pitch, yaw)
    * @author Ren kunzhao
    * @see  <ocs2_robotic_tools/common/RotationTransforms.h>
    *       <ocs2_switched_model_interface/core/Rotations.h>
    *       <ocs2_anymal_commands/src/LoadMotions.cpp> func readMotion
    */
    Vector3d eulerZyxToXyz(const Vector3d eulerZyx){
        const auto originalR = getRotationMatrixFromZyxEulerAngles(eulerZyx);

        auto quat = getQuaternionFromEulerAnglesZyx(eulerZyx);
        auto eulerXyz = switched_model::eulerAnglesFromQuaternionBaseToOrigin(quat);
        ocs2::makeEulerAnglesUnique(eulerXyz);
        eulerXyz[2] = ocs2::moduloAngleWithReference(eulerXyz[2], preEulerXyz_[2]);
        preEulerXyz_ = eulerXyz;

        const auto newR = switched_model::rotationMatrixBaseToOrigin(eulerXyz);

        if(quat.toRotationMatrix().isApprox(originalR) && newR.isApprox(originalR) && newR.isApprox(quat.toRotationMatrix())){
            // std::cout << "the eulerZyx " << eulerZyx.transpose() << " corresponds to eulerXyz " << eulerXyz.transpose() << std::endl;
        }
        else{
            throw std::runtime_error("[PerceptiveMrtInterface] euler angles conversion failed!");
        }

        return eulerXyz;
    }

    /**
    * @brief convert XYZ euler angles in switched_model to ZYX euler angles in ocs2_centroidal_model, all euler angles here are Intrinsic Rotation
    * @param[in] eulerXyz XYZ-euler angles in order (roll, pitch, yaw)
    * @param[out] eulerZyx ZYX-euler angles in order (yaw, pitch, roll)
    * @author Ren kunzhao
    * @see the inverse of eulerZyxToXyz
    */
    Vector3d eulerXyzToZyx(const Vector3d eulerXyz){
        auto originalR = switched_model::rotationMatrixBaseToOrigin(eulerXyz); 

        auto quat = switched_model::quaternionBaseToOrigin(eulerXyz);
        auto eulerZyx = quat.toRotationMatrix().eulerAngles(2, 1, 0);
        ocs2::makeEulerAnglesUnique(eulerZyx);
        eulerZyx[0] = ocs2::moduloAngleWithReference(eulerZyx[0], preEulerZyx_[0]);
        preEulerZyx_ = eulerZyx;

        const auto newR = getRotationMatrixFromZyxEulerAngles(eulerZyx);

        if(quat.toRotationMatrix().isApprox(originalR) && newR.isApprox(originalR) && newR.isApprox(quat.toRotationMatrix())){
            // std::cout << " the eulerXyz " << eulerXyz.transpose() << " corresponds to eulerZyx " << eulerZyx.transpose() << std::endl;
        }
        else{
            throw std::runtime_error("[PerceptiveMrtInterface] euler angles conversion failed!");
        }

        return eulerZyx;
    }
    
    /**
    * Computes the switched model state from rigid body dynamics model state
    * @note this function is used in obsCentroidalToSwitched so we can get switched model state using the rbdstate from computeCentroidalStateFromRbdModel
    *
    * @param [in] rbdState = [base eulerZyx rad(3), base pos(3), joint positions(12), base angVel world rad/s(3), base linearVel world(3), joint velocities(12)] 36
    * @return switchedState: ocs2 switched-model state vector
    * @see CentroidalModelRbdConversions::computeCentroidalStateFromRbdModel
    */
    vector_t computeSwitchedStateFromRbdModel(const vector_t& rbdState){
        using namespace switched_model;
        const auto n = centroidalModelInfo_.generalizedCoordinatesNum;
        const auto nj = centroidalModelInfo_.actuatedDofNum;

        const auto eulerZyx = rbdState.head<3>();
        const auto basePos = rbdState.segment<3>(3);
        const Vector3d baseAngVelInWorld = rbdState.segment(n, 3);
        const Vector3d baseLinVelInWorld = rbdState.segment(n+3, 3);
        const auto qJoints = rbdState.segment(6, nj);

        auto eulerXyz = eulerZyxToXyz(eulerZyx);
        auto baseAngVelInBase = rotateVectorOriginToBase(baseAngVelInWorld, eulerXyz);
        auto baseLinVelInBase = rotateVectorOriginToBase(baseLinVelInWorld, eulerXyz);
        // baseAngVelInBase[2] = 0;

        VectorXd switchedState = VectorXd::Zero(6+n);
        switchedState << eulerXyz, basePos, baseAngVelInBase, baseLinVelInBase, qJoints;
        return switchedState;
    }

    /**
     * @brief convert state&input in ocs2_centroidal_model to state&input in switched_model
     * @author Ren kunzhao
     *
    * @note ocs2_centroidal_model definition
    * @see ocs2_centroidal_model/CentroidalModelPinocchioMapping.h
    *
    * State: x = [ linear_momentum / mass, angular_momentum / mass, base_position, base_orientation_zyx, joint_positions ]'
    * @remark: The linear and angular momenta are expressed with respect to the centroidal frame (a frame centered at
    * the CoM and aligned with the inertial frame).
    *
    * Input: u = [ contact_forces, contact_wrenches, joint_velocities ]'
    * @remark: Contact forces and wrenches are expressed with respect to the inertial frame.

    * @note switched_model definition
    * @see ocs2_switched_model_interface/core/SwitchedModel.h
    * state = [theta, p, w, v, q(2x)]
    * theta: EulerXYZ (3x1)
    * p: Base position in Origin frame (3x1)
    * w: Base angular velocity in Base Frame (3x1)
    * v: Base linear velocity in Base Frame (3x1)
    * q: Joint angles per leg [HipZ HipX HipY Knee AnkleY AnkleX] (6x1) [2x]

    * input = [Wrench(2x), qj (2x)]
    * Wrench: [Torque and Force] at the EE [L, R] in Base Frame (6x1)
    * qj: Joint velocities per leg [HipZ HipX HipY Knee AnkleY AnkleX] (6x1)
    */
    SystemObservation obsCentroidalToSwitched(const SystemObservation& centroidalSystemObs) {
        // time mode
        SystemObservation switchedSystemObs;
        switchedSystemObs.time = centroidalSystemObs.time;
        switchedSystemObs.mode = centroidalSystemObs.mode;

        // state
        switchedSystemObs.state.setZero(centroidalModelInfo_.stateDim);
        auto rbdState = rbdConversions_->computeRbdStateFromCentroidalModel(centroidalSystemObs.state, centroidalSystemObs.input);
        switchedSystemObs.state = computeSwitchedStateFromRbdModel(rbdState);

        // input
        switchedSystemObs.input.setZero(centroidalModelInfo_.inputDim);
        Vector3d eulerZyx = rbdState.head<3>();
        auto baseToWorldR = getRotationMatrixFromZyxEulerAngles(eulerZyx);

        auto num3Dof = centroidalModelInfo_.numThreeDofContacts;
        auto num6Dof = centroidalModelInfo_.numSixDofContacts;
        if(num3Dof!=switched_model::NUM_3Dof_CONTACT_POINTS || num6Dof!=switched_model::NUM_6Dof_CONTACT_POINTS){
            throw runtime_error("[PerceptiveMrtInterface] contact number not matched");
        }
        else{
            /**
             * @see ocs2_centroidal_model/src/ModelHelperFunctions.cpp getNormalizedCentroidalMomentumRate
            */
            for (size_t i = 0; i < num3Dof; i++) {
                auto startIndex = 3*i;
                const auto contactForceInWorldFrame = centroidal_model::getContactForces(centroidalSystemObs.input, i, centroidalModelInfo_);
                switchedSystemObs.input.segment<3>(startIndex) = baseToWorldR.transpose() * contactForceInWorldFrame;
            }  // end of i loop

            for (size_t i = num3Dof; i < num3Dof + num6Dof; i++) {
                auto startIndex = 3*num3Dof + 6*(i-num3Dof);
                const auto contactForceInWorldFrame = centroidal_model::getContactForces(centroidalSystemObs.input, i, centroidalModelInfo_);
                const auto contactTorqueInWorldFrame = centroidal_model::getContactTorques(centroidalSystemObs.input, i, centroidalModelInfo_);

                switchedSystemObs.input.segment<3>(startIndex) = baseToWorldR.transpose() * contactTorqueInWorldFrame;
                switchedSystemObs.input.segment<3>(startIndex+3) = baseToWorldR.transpose() * contactForceInWorldFrame;
            }  // end of i loop
            switchedSystemObs.input.tail(centroidalModelInfo_.actuatedDofNum) = centroidalSystemObs.input.tail(centroidalModelInfo_.actuatedDofNum);
        }

        checkConversion(centroidalSystemObs, switchedSystemObs, "obsCentroidalToSwitched");

        return switchedSystemObs;
    }

    /**
    * Computes the rigid body dynamics model state from switched model state
    * @note: The output rbdState contains non-local base velocities (expressed in world frame)
    *
    * @param [in] switchedState: ocs2 switched-model state vector
    * @param [in] switchedInput: ocs2 switched-model input vector
    * @return rbdState = [base eulerZyx rad(3), base pos(3), joint positions(12), base angVel world rad/s(3), base linearVel world(3), joint velocities(12)] 36
    * @see CentroidalModelRbdConversions::computeRbdStateFromCentroidalModel
    */
    vector_t computeRbdStateFromSwitchedModel(const vector_t& switchedState, const vector_t& switchedInput){
        using namespace switched_model;
        const auto basePose = getBasePose(switchedState);
        const auto basePos = getPositionInOrigin(basePose);
        const auto eulerXyz = getOrientation(basePose);
        const auto baseVelInBase = getBaseLocalVelocities(switchedState);
        const auto baseAngVelInBase = getAngularVelocity(baseVelInBase);
        const auto baseLinVelInBase = getLinearVelocity(baseVelInBase);
        const auto qJoints = getJointPositions(switchedState);
        const auto qdJoints = getJointVelocities(switchedInput);

        auto eulerZyx = eulerXyzToZyx(eulerXyz);
        auto baseAngVelInWorld = rotateVectorBaseToOrigin(baseAngVelInBase, eulerXyz);
        auto baseLinVelInWorld = rotateVectorBaseToOrigin(baseLinVelInBase, eulerXyz);
        
        VectorXd rbdState(2*centroidalModelInfo_.generalizedCoordinatesNum);
        rbdState << eulerZyx, basePos, qJoints, baseAngVelInWorld, baseLinVelInWorld, qdJoints;
        return rbdState;
    }

    /**
     * @brief convert state&input in switched_model to state&input in ocs2_centroidal_model
     * @author Ren kunzhao
    */
    SystemObservation obsSwitchedToCentroidal(const SystemObservation& switchedSystemObs) {
        // time mode
        SystemObservation centroidalSystemObs;
        centroidalSystemObs.time = switchedSystemObs.time;
        centroidalSystemObs.mode = switchedSystemObs.mode;

        /**
        * @brief convert state in switched_model to state in ocs2_centroidal_model including the conversion of baseVelInBase to comNormalizedMomentum
        * @see computeCentroidalStateFromRbdModel in <ocs2_centroidal_model/CentroidalModelRbdConversions.h>
        * @note in this function first convert switched_model state to rbdstate 
        * then get centroidal_model state using computeCentroidalStateFromRbdModel in <ocs2_centroidal_model/CentroidalModelRbdConversions.h>
        */
        centroidalSystemObs.state.setZero(centroidalModelInfo_.stateDim);
        auto rbdState = computeRbdStateFromSwitchedModel(switchedSystemObs.state, switchedSystemObs.input);
        centroidalSystemObs.state = rbdConversions_->computeCentroidalStateFromRbdModel(rbdState);

        // input
        centroidalSystemObs.input.setZero(centroidalModelInfo_.inputDim);
        Vector3d eulerZyx = rbdState.head<3>();
        auto baseToWorldR = getRotationMatrixFromZyxEulerAngles(eulerZyx);

        auto num3Dof = switched_model::NUM_3Dof_CONTACT_POINTS;
        auto num6Dof = switched_model::NUM_6Dof_CONTACT_POINTS;
        if(num3Dof!= centroidalModelInfo_.numThreeDofContacts || num6Dof!=centroidalModelInfo_.numSixDofContacts ){
            throw runtime_error("[PerceptiveMrtInterface] contact number not matched");
        }
        else{
            /**
             * @see ocs2_centroidal_model/src/ModelHelperFunctions.cpp getNormalizedCentroidalMomentumRate
            */
            for (size_t i = 0; i < num3Dof; i++) {
                auto startIndex = 3*i;
                const auto contactForceInBaseFrame = switchedSystemObs.input.segment<3>(startIndex);
                centroidalSystemObs.input.segment<3>(startIndex) = baseToWorldR * contactForceInBaseFrame;
            }  // end of i loop

            for (size_t i = num3Dof; i < num3Dof + num6Dof; i++) {
                auto startIndex = 3*num3Dof + 6*(i-num3Dof);
                const auto contactTorqueInBaseFrame = switchedSystemObs.input.segment<3>(startIndex);
                const auto contactForceInBaseFrame = switchedSystemObs.input.segment<3>(startIndex+3);

                centroidalSystemObs.input.segment<3>(startIndex) = baseToWorldR * contactForceInBaseFrame;
                centroidalSystemObs.input.segment<3>(startIndex+3) = baseToWorldR * contactTorqueInBaseFrame;
            }  // end of i loop
            centroidalSystemObs.input.tail(centroidalModelInfo_.actuatedDofNum) = switchedSystemObs.input.tail(centroidalModelInfo_.actuatedDofNum);
        }

        checkConversion(centroidalSystemObs, switchedSystemObs, "obsSwitchedToCentroidal");

        return centroidalSystemObs;
    }

    /**
    * @brief convert acc in base frame to world frame
    * @param[in] accInBase = [angularAcc, linearAcc] expressed in base frame
    * @param[in] velInBase = [angularVel, linearVel] expressed in base frame
    * @param[in] baseToWorldR rotation Matrix that transform vector in base frame to world frame
    * @param[out] accInWorld = [angularVel, linearVel] expressed in world frame
    * @author Ren kunzhao
    */
    Vector6d accBaseToWorld(const Vector6d& accInBase, const Vector6d& velInBase, const Matrix3d& baseToWorldR){
        Vector3d angAccInBase, linAccInBase, angVelInBase, linVelInBase, angAccInWorld, linAccInWorld;
        angAccInBase = accInBase.head<3>();
        linAccInBase = accInBase.tail<3>();
        angVelInBase = velInBase.head<3>();
        linVelInBase = velInBase.tail<3>();
        angAccInWorld = baseToWorldR * angAccInBase;
        linAccInWorld = baseToWorldR * (linAccInBase + angVelInBase.cross(linVelInBase));
        Vector6d accInWorld;
        accInWorld << angAccInWorld, linAccInWorld;
        return accInWorld;
    }

    /**
    * @brief check the wrench conversion using acc
    * @author Ren kunzhao
    * @see <ocs2_centroidal_model/CentroidalModelRbdConversions.h> and <<Centroidal dynamics of a humanoid robot>>
    * @see ocs2_switched_model_interface/src/dynamics/ComKinoSystemDynamicsAd.cpp computeComStateDerivative
    */ 
    bool checkConversion(const SystemObservation& centroidalSystemObs, const SystemObservation& switchedSystemObs, const std::string& conversionType){
        // state
        auto rbdStateCen = rbdConversions_->computeRbdStateFromCentroidalModel(centroidalSystemObs.state, centroidalSystemObs.input);
        auto rbdStateSwi = computeRbdStateFromSwitchedModel(switchedSystemObs.state, switchedSystemObs.input);

        if(!rbdStateCen.isApprox(rbdStateSwi)){
            std::cout << conversionType << std::endl;
            std::cout << "rbdStateCen: " << rbdStateCen.transpose() << std::endl;
            std::cout << "rbdStateSwi: " << rbdStateSwi.transpose() << std::endl;
            return false;
        }

        // centroidal model acc in world
        Vector6d baseAccInWorldSwi, baseAccInWorldCen;
        Vector6d basePose, baseVelInWorld;
        rbdConversions_->computeBaseKinematicsFromCentroidalModel(centroidalSystemObs.state, centroidalSystemObs.input, vector_t::Zero(centroidalModelInfo_.actuatedDofNum), 
                                                                basePose, baseVelInWorld, baseAccInWorldCen);
        Vector3d eulerZyx = basePose.tail<3>();
        auto baseToWorldR = getRotationMatrixFromZyxEulerAngles(eulerZyx);

        // switched model acc in base
        const auto comStateDerivative = switched_model::ComKinoSystemDynamicsAd::computeComStateDerivative(switchedModelInterface_->getComModel(),
            switchedModelInterface_->getKinematicModel(), (switched_model::comkino_state_t)switchedSystemObs.state, (switched_model::comkino_input_t)switchedSystemObs.input);
        Vector6d baseVelInBase, baseAccInBase;
        baseVelInBase = switched_model::getBaseLocalVelocities(switchedSystemObs.state);
        baseAccInBase = comStateDerivative.tail<6>();

        auto baseAccInWorld = accBaseToWorld(baseAccInBase, baseVelInBase, baseToWorldR);
        baseAccInWorldSwi << baseAccInWorld.tail<3>(), baseAccInWorld.head<3>();

        if((baseAccInWorldCen-baseAccInWorldSwi).norm()>0.5){
            // std::cout << conversionType << std::endl;
            // std::cout << "[Cen]: " << centroidalSystemObs.input.transpose() << std::endl;
            // std::cout << "[Swi]: " << switchedSystemObs.input.transpose() << std::endl;
            // std::cout << "[Cen]: " << baseAccInWorldCen.transpose() << std::endl;
            // std::cout << "[Swi]: " << baseAccInWorldSwi.transpose() << std::endl;
            // std::cout << std::endl;
            return false;
        }

        return true;

    }

};

}
