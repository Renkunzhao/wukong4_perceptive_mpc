# perceptive_mpc_ws

## Overview
本项目基于ETH Zurich的Robotic Systems Lab（RSL）实验室的两项工作：[OCS2](https://github.com/leggedrobotics/ocs2)（Optimal Control for Switched Systems）和[elevation_mapping_cupy](https://github.com/leggedrobotics/elevation_mapping_cupy)。通过结合这两项工作的成果，本项目旨在实现高效的最优控制和精确的地形映射，为机器人系统提供可靠的移动和操作能力。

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

## switched model pinocchioInterface
* pinocchio state = [basePos(0-2) baseQuad(3-6) q(7-18)]

* basePos: Base position in Origin frame (3x1)
* baseQuad: (x,y,z,w) (4x1)
* q: Joint angles per leg [HipZ HipX HipY Knee AnkleY AnkleX] (6x1) [2x]

* pinocchio velocity = [v(0-2) w(3-5) qj(6-17)]

* v: Base linear velocity in Base Frame (3x1)
* w: Base angular velocity in Base Frame (3x1)
* qj: Joint velocities per leg [HipZ HipX HipY Knee AnkleY AnkleX] (6x1)

* src/ocs2/ocs2_robotic_examples/ocs2_perceptive_anymal/ocs2_anymal_models/src/QuadrupedCom.cpp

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