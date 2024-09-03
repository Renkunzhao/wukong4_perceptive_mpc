//
// Created by rgrandia on 04.05.20.
// Modified by rkz on 05.15.24.
//

#include "ocs2_anymal_commands/PoseCommandToCostDesiredRos.h"

#include <ocs2_core/misc/LoadData.h>

namespace switched_model {

PoseCommandToCostDesiredRos::PoseCommandToCostDesiredRos(::ros::NodeHandle& nodeHandle, const std::string& configFile) {
  boost::property_tree::ptree pt;
  boost::property_tree::read_info(configFile, pt);
  targetDisplacementVelocity = pt.get<scalar_t>("targetDisplacementVelocity");
  targetDisplacementAcceleration = pt.get<scalar_t>("targetDisplacementAcceleration");
  targetDisplacementVelocity_X = pt.get<scalar_t>("targetDisplacementVelocity_X");
  targetDisplacementVelocity_Y = pt.get<scalar_t>("targetDisplacementVelocity_Y");
  targetRotationVelocity = pt.get<scalar_t>("targetRotationVelocity");
  trajGenerationTimeInterval = pt.get<scalar_t>("trajGenerationTimeInterval");
  comHeight = pt.get<scalar_t>("comHeight");
  ocs2::loadData::loadEigenMatrix(configFile, "defaultJointState", defaultJointState);

  // Setup ROS communication
  terrainSubscriber_ = nodeHandle.subscribe("/convex_plane_decomposition_ros/planar_terrain", 1, &PoseCommandToCostDesiredRos::terrainCallback, this);
  motionTargetSubscriber_ = nodeHandle.subscribe("/wukong4_hw/motion_target", 1, &PoseCommandToCostDesiredRos::motionTargetCallback, this);

}

ocs2::TargetTrajectories PoseCommandToCostDesiredRos::commandLineToTargetTrajectories(const vector_t& commadLineTarget,
                                                                                      const ocs2::SystemObservation& observation) const {
  auto deg2rad = [](scalar_t deg) { return (deg * M_PI / 180.0); };

  // Command to desired Base
  // x, y are relative, z is relative to terrain + default offset;
  vector3_t comPositionDesired{commadLineTarget(0) + observation.state[3], commadLineTarget(1) + observation.state[4], commadLineTarget(2) + comHeight};
  // Roll and pitch are absolute, yaw is relative
  vector3_t comOrientationDesired{deg2rad(commadLineTarget(3)), deg2rad(commadLineTarget(4)), deg2rad(commadLineTarget(5)) + observation.state[2]};
  const auto desiredTime =
      desiredTimeToTargetBeta(deg2rad(commadLineTarget(5)), commadLineTarget(0), commadLineTarget(1));

  if(desiredTime == 0){
    throw std::runtime_error("[PoseCommandToCostDesiredRos] x y yaw can't all be zero."); 
  }

  const double dtRef = 0.05;
  const BaseReferenceHorizon commandHorizon{dtRef, size_t(desiredTime / dtRef) + 1};
  BaseReferenceCommand command;
  command.baseHeight = comHeight;
  command.yawRate = deg2rad(commadLineTarget(5)) / desiredTime;
  command.headingVelocity = commadLineTarget(0) / desiredTime;
  command.lateralVelocity = commadLineTarget(1) / desiredTime;

  BaseReferenceCommandBeta commandBeta;
  commandBeta.baseHeight = comHeight;
  commandBeta.dyaw = deg2rad(commadLineTarget(5));
  commandBeta.dx = commadLineTarget(0);
  commandBeta.dy = commadLineTarget(1);
  commandBeta.t_total = desiredTime;
  commandBeta.acc = targetDisplacementAcceleration;
  commandBeta.maxvx = targetDisplacementVelocity_X;
  commandBeta.maxvy = targetDisplacementVelocity_Y;

  BaseReferenceState initialBaseState{observation.time, getPositionInOrigin(getBasePose(observation.state)), 
                                      getOrientation(getBasePose(observation.state))};

  BaseReferenceTrajectory terrainAdaptedBaseReference;
  if(terrainFlag_){  // Terrain adaptation
    std::lock_guard<std::mutex> lock(terrainMutex_);
    terrainAdaptedBaseReference = generateExtrapolatedBaseReferenceBeta(commandHorizon, initialBaseState, commandBeta, planarTerrain_.gridMap);
  }
  else {
        terrainAdaptedBaseReference = generateExtrapolatedBaseReferenceBeta(commandHorizon, initialBaseState, commandBeta, TerrainPlane());
  }
  
  ocs2::TargetTrajectories targetTrajectories;
  targetTrajectories.timeTrajectory.push_back(observation.time);
  targetTrajectories.stateTrajectory.push_back(observation.state);
  targetTrajectories.stateTrajectory[0].segment<12>(12) = defaultJointState;
  // targetTrajectories.inputTrajectory.push_back(observation.input);
  targetTrajectories.inputTrajectory.push_back(vector_t::Zero(INPUT_DIM));
  for (int k = 0; k < terrainAdaptedBaseReference.time.size(); ++k) {
    targetTrajectories.timeTrajectory.push_back(terrainAdaptedBaseReference.time[k]);

    const auto R_WtoB = rotationMatrixOriginToBase(terrainAdaptedBaseReference.eulerXyz[k]);

    Eigen::VectorXd costReference(switched_model::STATE_DIM);
    costReference << terrainAdaptedBaseReference.eulerXyz[k], terrainAdaptedBaseReference.positionInWorld[k],
        R_WtoB * terrainAdaptedBaseReference.angularVelocityInWorld[k], R_WtoB * terrainAdaptedBaseReference.linearVelocityInWorld[k],
        // getJointPositions(observation.state);
        defaultJointState;
    targetTrajectories.stateTrajectory.push_back(std::move(costReference));
    targetTrajectories.inputTrajectory.push_back(vector_t::Zero(INPUT_DIM));
  }
  targetTrajectories.stateTrajectory.back().segment<6>(6) = vector6_t::Zero();
  return targetTrajectories;
}

ocs2::TargetTrajectories PoseCommandToCostDesiredRos::HWCommandToTargetTrajectories(const ocs2::vector_t& baseLimit, const ocs2::SystemObservation& observation) {
    ocs2::TargetTrajectories targetTrajectories;
  if(update){
    // Command to desired Base

    // baseLimit = [absXvel, absYvel, deltaZ, absRoll, absPitch, deltaYaw]
    // TODO limit (but actually statemachinecontroller has dealt with velLimit)

    // x, y are relative, z is relative to terrain + default offset;
    scalar_t comPositionDesired_x = absBaseVelTarg_b(0) * trajGenerationTimeInterval + observation.state[3];
    scalar_t comPositionDesired_y = absBaseVelTarg_b(1) * trajGenerationTimeInterval + observation.state[4];
    scalar_t comPositionDesired_z = absBaseVelTarg_b(2) * trajGenerationTimeInterval + comHeight;
    vector3_t comPositionDesired{comPositionDesired_x, comPositionDesired_y, comPositionDesired_z};

    // Roll and pitch are absolute, yaw is relative
    vector3_t comOrientationDesired{deltaAngTarg_b(0), deltaAngTarg_b(1), deltaAngTarg_b(2) + observation.state[2]};

    const double dtRef = 0.1;
    const BaseReferenceHorizon commandHorizon{dtRef, size_t(trajGenerationTimeInterval / dtRef) + 1};
    BaseReferenceCommand command;
    command.baseHeight = comHeight;
    command.yawRate = deltaAngTarg_b(2)/ trajGenerationTimeInterval;
    command.headingVelocity = absBaseVelTarg_b(0);
    command.lateralVelocity = absBaseVelTarg_b(1);

    BaseReferenceState initialBaseState{observation.time, getPositionInOrigin(getBasePose(observation.state)), 
                                        getOrientation(getBasePose(observation.state))};

    BaseReferenceTrajectory terrainAdaptedBaseReference;
    if(terrainFlag_){  // Terrain adaptation
      std::lock_guard<std::mutex> lock(terrainMutex_);
      terrainAdaptedBaseReference = generateExtrapolatedBaseReference(commandHorizon, initialBaseState, command, planarTerrain_.gridMap);
    }
    else {
      terrainAdaptedBaseReference = generateExtrapolatedBaseReference(commandHorizon, initialBaseState, command, TerrainPlane());
    }
    targetTrajectories.timeTrajectory.push_back(observation.time);
    targetTrajectories.stateTrajectory.push_back(observation.state);
    targetTrajectories.stateTrajectory[0].segment<12>(12) = defaultJointState;
    // targetTrajectories.inputTrajectory.push_back(observation.input);
    targetTrajectories.inputTrajectory.push_back(vector_t::Zero(INPUT_DIM));
    for (int k = 0; k < terrainAdaptedBaseReference.time.size(); ++k) {
      targetTrajectories.timeTrajectory.push_back(terrainAdaptedBaseReference.time[k]);

      const auto R_WtoB = rotationMatrixOriginToBase(terrainAdaptedBaseReference.eulerXyz[k]);

      Eigen::VectorXd costReference(switched_model::STATE_DIM);
      costReference << terrainAdaptedBaseReference.eulerXyz[k], terrainAdaptedBaseReference.positionInWorld[k],
          R_WtoB * terrainAdaptedBaseReference.angularVelocityInWorld[k], R_WtoB * terrainAdaptedBaseReference.linearVelocityInWorld[k],
          // getJointPositions(observation.state);
          defaultJointState;
      targetTrajectories.stateTrajectory.push_back(std::move(costReference));
      targetTrajectories.inputTrajectory.push_back(vector_t::Zero(INPUT_DIM));
    }
    targetTrajectories.stateTrajectory.back().segment<6>(6) = vector6_t::Zero();

    update = false;
  }

  return targetTrajectories;
}

void PoseCommandToCostDesiredRos::terrainCallback(const convex_plane_decomposition_msgs::PlanarTerrain::ConstPtr& msg) {
  std::lock_guard<std::mutex> lock(terrainMutex_);
  terrainFlag_ = true;
  planarTerrain_ = convex_plane_decomposition::fromMessage(*msg);
}

scalar_t PoseCommandToCostDesiredRos::desiredTimeToTarget(scalar_t dyaw, scalar_t dx, scalar_t dy) const {
  scalar_t rotationTime = std::abs(dyaw) / targetRotationVelocity;
  scalar_t displacementTime_X = std::abs(dx) / targetDisplacementVelocity_X;
  scalar_t displacementTime_Y = std::abs(dy) / targetDisplacementVelocity_Y;

  return std::max(rotationTime, std::max(displacementTime_X, displacementTime_Y));
}

scalar_t PoseCommandToCostDesiredRos::desiredTimeToTargetBeta(scalar_t dyaw, scalar_t dx, scalar_t dy) const {
  scalar_t rotationTime = std::abs(dyaw) / targetRotationVelocity;
  scalar_t thresholdX = targetDisplacementVelocity_X * targetDisplacementVelocity_X / targetDisplacementAcceleration;
  scalar_t thresholdY = targetDisplacementVelocity_Y * targetDisplacementVelocity_Y / targetDisplacementAcceleration;
  scalar_t displacementTime_X, displacementTime_Y;
  if(std::abs(dx) <= thresholdX) displacementTime_X = 2 * sqrt(std::abs(dx) / targetDisplacementAcceleration);
  else{
    displacementTime_X = 2 * targetDisplacementVelocity_X / targetDisplacementAcceleration + (std::abs(dx) - thresholdX) / targetDisplacementVelocity_X;
  }
  if(std::abs(dy) <= thresholdY) displacementTime_Y = 2 * sqrt(std::abs(dy) / targetDisplacementAcceleration);
  else{
    displacementTime_Y = 2 * targetDisplacementVelocity_Y / targetDisplacementAcceleration + (std::abs(dy) - thresholdY) / targetDisplacementVelocity_Y;
  }

  return std::max(rotationTime, std::max(displacementTime_X, displacementTime_Y));
}

void PoseCommandToCostDesiredRos::motionTargetCallback(const wukong4_hw_msgs::motionTarget& msg){
  // std::lock_guard<std::mutex> lock(motionTargetMutex_);
  update = true;
  for(int index = 0; index < 3; index++){
      absBaseVelTarg_b(index) = msg.absBaseVelTarg_b[index];
      deltaAngTarg_b(index) = msg.deltaAngTarg_b[index];
  }
}

}  // namespace switched_model
