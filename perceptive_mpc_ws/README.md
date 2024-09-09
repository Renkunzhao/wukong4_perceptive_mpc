# perceptive_mpc_ws

# Overview
本项目基于ETH Zurich的Robotic Systems Lab（RSL）实验室的两项工作：[OCS2](https://github.com/leggedrobotics/ocs2)（Optimal Control for Switched Systems）和[elevation_mapping_cupy](https://github.com/leggedrobotics/elevation_mapping_cupy)。通过结合这两项工作的成果，本项目旨在结合感知信息规划仿人机器人的运动，使其可以通过台阶、斜坡等结构化地形。

| Terrain       | Height |
| ------------- | ------ |
| step, hurdles | 0.2m   |
| five_steps    | 0.6m   |
| slopes        | 0.6m   |

# 缩写
| 名词      | 维度    | 含义    |
| --------- | ------ | -------- |
| p         | 3x1   | pos of base |
| q         | 3x1   | Quaternion of base |
| eulerZyx  | 3x1   | euler angle(Zyx) of base |
| eulerXyz  | 3x1   | euler angle(Xyz) of base |
| vb        | 3x1   | linear velocity of base in base frame |
| vw        | 3x1   | linear velocity of base in world frame |
| wb        | 3x1   | angular velocity of base in base frame |
| ww        | 3x1   | angular velocity of base in world frame |
| ab        | 3x1   | linear acceleration of base in base frame | 
| qj        | 12x1  | joint position, in order Hipz, Hipx, Hipy, Knee, AnkleY, AnkleX (L,R) |
| dqj       | 12x1  | joint velocity |
| ddqj      | 12x1  | joint acceleration |
| τj        | 12x1  | joint torque |
| fw        | 3x1   | end effector force in world frame |
| τw        | 3x1   | end effector torque in world frame |
| fl        | 3x1   | end effector force in local frame |
| τl        | 3x1   | end effector torque in local frame |

# [Switched model state](src/ocs2_perceptive_anymal/ocs2_switched_model_interface/include/ocs2_switched_model_interface/core/SwitchedModel.h)
- state = [eulerXyz, p, wb, vb, qj]
- input = [fl_left, τl_left, fl_right, τl_right, dqj]

## [Pinocchio Interface](src/ocs2_perceptive_anymal/ocs2_anymal_models/src/QuadrupedCom.cpp)
- gc = [p, q(x,y,z,w) qj]
- gv = [vb, wb, dqj]

# [Rigid body dynamics model state (rbdState)](../ocs2_ws/src/ocs2/ocs2_pinocchio/ocs2_centroidal_model/include/ocs2_centroidal_model/CentroidalModelRbdConversions.h)
- state = [eulerZyx, p, qj, ww, vw, dqj]

# [Centroidal Model state](../ocs2_ws/src/ocs2/ocs2_pinocchio/ocs2_centroidal_model/include/ocs2_centroidal_model/CentroidalModelPinocchioMapping.h)
 * ocs2_pinocchio/ocs2_centroidal_model/include/ocs2_centroidal_model/CentroidalModelPinocchioMapping.h
 *
 * State: x = [ linear_momentum / mass, angular_momentum / mass, base_position, base_orientation_zyx, joint_positions ]'
 * @remark: The linear and angular momenta are expressed with respect to the centroidal frame (a frame centered at
 * the CoM and aligned with the inertial frame).
 *
 * Input: u = [ contact_forces, contact_wrenches, joint_velocities ]'
 * @remark: Contact forces and wrenches are expressed with respect to the inertial frame.
 *
 *
 * Pinocchio Joint Positions: qPinocchio = [ base_position, base_orientation_zyx, joint_positions ]'
 * @remark: Base position is expressed with respect to the inertial frame
 *
 * Pinocchio Joint Velocities: vPinocchio = [ base_linear_velocity, base_orientation_zyx_derivatives, joint_velocities ]'
 * @remark: Base linear velocity is expressed with respect to the inertial frame
 
## Centroidal Model PinocchioInterface
 * src/ocs2/ocs2_pinocchio/ocs2_centroidal_model/src/FactoryFunctions.cpp
 * @function: createPinocchioInterface()
 * @remark: generalized position/velocities in ocs3 pinocchio interface is different from normal pinocchio because the floating base is add by:
 *  jointComposite.addJoint(pinocchio::JointModelTranslation());
 *  jointComposite.addJoint(pinocchio::JointModelSphericalZYX()); 
 
# raisim
* gc = [p, q, qj]
* gc = [vw, ww, dqj]
* https://raisim.com/sections/ArticulatedSystem.html#id1
* https://raisim.com/sections/ConventionsAndNotations.html

# [wukong4_hw](src/wukong4_hw/hardware/include/robot/robot_defined.h)
* gyro = [eulerXyz(deg), wb, ab]
* joint order = [WAIST, rightArm(shoulderzxy, elbow)(4), leftArm(shoulderzxy, elbow)(4), rightLeg(hipzxy, knee, ankleyx)(6), leftLeg(hipzxy, knee, ankleyx)(6)] 

# rbdl mujoco pinocchio
* rbdl pinocchio mujoco has different convention representing generalized coordinate, velocity, acceleration torque and forces
* mujoco = [x, y, z, qw, qx, qy, qz, joints]
* pinocchio = [x, y, z, qx, qy, qz, qw, joints ....]
* rbdl: [x, y, z, qx, qy, qz, joints ...., qw]
* linear velocities, accelerations and are in world frame for rbdl and mujoco while in base frame for pinocchio 
* angular parts are in base frame for all of them
* All the forces/momentum/ect in pinocchio are [linear, angular] in rbdl it's [angular, linear]
* https://github.com/google-deepmind/mujoco/issues/691
* https://github.com/stack-of-tasks/pinocchio/issues/1721