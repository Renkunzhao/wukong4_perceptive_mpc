#include "wukong4_estimation/PerceptiveState.h"

#include <ocs2_robotic_tools/common/RotationTransforms.h>

namespace StateEstimate{

PerceptiveState::PerceptiveState(ros::NodeHandle nodeHandle, KinematicsFunc eeKinematicsFunc, size_t numJoint, size_t numContacts)
    : LinearKalmanFilter(eeKinematicsFunc, numJoint, numContacts) {

    odomSub_ = nodeHandle.subscribe("/perceptive/Odometry", 1, &PerceptiveState::odomCallback, this);
    terrainSub_ = nodeHandle.subscribe("/convex_plane_decomposition_ros/filtered_map", 1, &PerceptiveState::terrainCallback, this);
}

VectorXd PerceptiveState::update() {
    // Call the update method of LinearKalmanFilter, the result will be stored in rbdState_
    LinearKalmanFilter::update();

    if (odomFlag_) {
        // // ROS_INFO_STREAM_THROTTLE(0.5 ,"[PerceptiveState] modify x y and orientation using odometry.");
        // nav_msgs::Odometry odom = *(odomBuffer_.readFromRT());

        // auto baseQuat = Eigen::Quaternion<double>(odom.pose.pose.orientation.w, odom.pose.pose.orientation.x,
        //                                           odom.pose.pose.orientation.y, odom.pose.pose.orientation.z);
        // Vector3d zyx = baseQuat.toRotationMatrix().eulerAngles(2, 1, 0);
        // ocs2::makeEulerAnglesUnique(zyx);
        // const auto yaw = ocs2::moduloAngleWithReference(zyx[0], zyxOffset_[0]);
        // zyxOffset_ << yaw, zyx[1], zyx[2];
        // rbdState_.segment<3>(0) = zyxOffset_;

        // rbdState_[3] = odom.pose.pose.position.x;
        // rbdState_[4] = odom.pose.pose.position.y;
        // rbdState_[5] = odom.pose.pose.position.z;

        // rbdState_[18] = odom.twist.twist.angular.x;
        // rbdState_[19] = odom.twist.twist.angular.y;
        // rbdState_[20] = odom.twist.twist.angular.z;
        // rbdState_[21] = odom.twist.twist.linear.x;
        // rbdState_[22] = odom.twist.twist.linear.y;
        // rbdState_[23] = odom.twist.twist.linear.z;
    }

    // terrian
    if (terrainFlag_) {
        // ROS_INFO_STREAM_THROTTLE(0.5 ,"[PerceptiveState] modify z using terrian.");
        // rbdState_[5] += terrainBuffer_.readFromRT()->atPosition("smooth_planar", {rbdState_[3], rbdState_[4]}, grid_map::InterpolationMethods::INTER_NEAREST);
    }

    ROS_DEBUG_STREAM_THROTTLE(0.5 ,"[PerceptiveState] updated rbdState:" << rbdState_.head<6>().transpose());

    return rbdState_;
}

} // namespace StateEstimate
