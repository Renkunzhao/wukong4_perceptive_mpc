//
// Created by rgrandia on 04.05.20.
// Modified by rkz on 05.15.24.
//

#pragma once

#include <mutex>

#include <ros/ros.h>
#include <visualization_msgs/Marker.h>

#include <ocs2_core/reference/TargetTrajectories.h>
#include <ocs2_mpc/SystemObservation.h>

#include <convex_plane_decomposition_ros/MessageConversion.h>

#include <ocs2_switched_model_interface/core/Rotations.h>
#include <ocs2_switched_model_interface/core/SwitchedModel.h>
#include <wukong4_hw_msgs/motionTarget.h>

#include "ReferenceExtrapolation.h"

/**
 * @brief This class converts pose commands for the base from the command line to ocs2::TargetTrajectories.
 *
 * @note It subscribes to /convex_plane_decomposition_ros/planar_terrain to use the 
 * generateExtrapolatedBaseReference function to adjust the base reference according to the terrain.
 * 
 * @todo Currently, only x, y, and yaw commands are handled. z, roll, and pitch commands are pending implementation.
 */

namespace switched_model {

class PoseCommandToCostDesiredRos {
 public:
  scalar_t targetDisplacementVelocity;
  scalar_t targetDisplacementVelocity_X;
  scalar_t targetDisplacementVelocity_Y;
  scalar_t targetDisplacementAcceleration;
  scalar_t targetRotationVelocity;
  scalar_t trajGenerationTimeInterval;
  scalar_t comHeight;
  joint_coordinate_t defaultJointState;

  /**
   * Constructor
   *
   * @param [in] nodeHandle:
   * @param [in] configFile: 
   *
   */
  PoseCommandToCostDesiredRos(::ros::NodeHandle& nodeHandle, const std::string& configFile);

  ocs2::TargetTrajectories commandLineToTargetTrajectories(const vector_t& commadLineTarget, const ocs2::SystemObservation& observation) const;
  ocs2::TargetTrajectories HWCommandToTargetTrajectories(const ocs2::vector_t& baseLimit, const ocs2::SystemObservation& observation);
 private:
  scalar_t desiredTimeToTarget(scalar_t dyaw, scalar_t dx, scalar_t dy) const;
  scalar_t desiredTimeToTargetBeta(scalar_t dyaw, scalar_t dx, scalar_t dy) const;

  void terrainCallback(const convex_plane_decomposition_msgs::PlanarTerrain::ConstPtr& msg);

  convex_plane_decomposition::PlanarTerrain planarTerrain_;
  bool terrainFlag_ = false;
  mutable std::mutex terrainMutex_;
  ros::Subscriber terrainSubscriber_;

  void motionTargetCallback(const wukong4_hw_msgs::motionTarget& msg);
  vector3_t absBaseVelTarg_b, deltaAngTarg_b;
  mutable std::mutex motionTargetMutex_;
  ros::Subscriber motionTargetSubscriber_;
  bool update{false};
};

}
