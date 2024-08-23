#pragma once

#include <ros/ros.h>
#include <realtime_tools/realtime_buffer.h>
#include <nav_msgs/Odometry.h>

// grid_map
#include <grid_map_ros/GridMapRosConverter.hpp>

#include "wukong4_estimation/LinearKalmanFilter.h"

namespace StateEstimate{

/**
 * This class implements a state estimator based on LKF for local state and perceptive information(from ros topic) for global state.
 */
class PerceptiveState : public LinearKalmanFilter {
public:
    PerceptiveState(ros::NodeHandle nodeHandle, KinematicsFunc eeKinematicsFunc, size_t numJoint, size_t numContacts);

    VectorXd update() override;
    
private:
    bool terrainFlag_ = false;
    realtime_tools::RealtimeBuffer<grid_map::GridMap> terrainBuffer_;
    ros::Subscriber terrainSub_;
    void terrainCallback(const grid_map_msgs::GridMap::ConstPtr& msg){
        terrainFlag_=true;
        grid_map::GridMap gridMap;
        grid_map::GridMapRosConverter::fromMessage(*msg, gridMap, {"smooth_planar"}, false, false);
        terrainBuffer_.writeFromNonRT(gridMap);
    };

    bool odomFlag_ = false;
    realtime_tools::RealtimeBuffer<nav_msgs::Odometry> odomBuffer_;
    ros::Subscriber odomSub_;
    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg){odomFlag_=true; odomBuffer_.writeFromNonRT(*msg);};

};

} // namespace StateEstimate