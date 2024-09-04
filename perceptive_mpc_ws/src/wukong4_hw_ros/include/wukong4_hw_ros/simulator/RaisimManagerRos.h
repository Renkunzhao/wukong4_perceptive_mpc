#pragma once
#include <iostream>

#include <nav_msgs/Odometry.h>
#include <pcl_conversions/pcl_conversions.h>  
#include <sensor_msgs/PointCloud2.h> 
#include <tf2_ros/transform_broadcaster.h>

#include <grid_map_ros/GridMapRosConverter.hpp>

#include <ocs2_core/thread_support/ExecuteAndSleep.h>
#include <ocs2_core/thread_support/SetThreadPriority.h>

// Plane segmentation
#include <convex_plane_decomposition/LoadGridmapFromImage.h>

// wukong_raisim
#include <ocs2_raisim_ros/RaisimHeightmapRosConverter.h>

// wukong4_hw
#include <RaisimManager.h>

/**
 * raisimManager目前有四个新功能：
 * 读取png生成地形
 * 可以将gridMap直接发布出来，在感知模块未搭建前作为cheat elevation map
 (该功能对于仅仅是将png转为gridMap来说没用，但是对于非png得到的地形，如multi-skill
 challenge，将其raisimHeightMap转为gridMap发布就很有必要)
 * 将lidar传感器的Pointcloud打包为ros msgs
 * 发布cheat navs msgs
 * (如果该功能完成，应该将原有的mrtcontroller中的simManager删除)
 */
class RaisimManagerRos : public RaisimManager {
   public:
    RaisimManagerRos(ros::NodeHandle nh, YAML::Node& cfg, GyroUnit* gyroPtr,
                     std::shared_ptr<RobotMotorData> robotDataPtr)
        : RaisimManager(cfg, gyroPtr, robotDataPtr, getTerrainFile(nh)), nh_(nh) {
        std::string terrainFile;
        nh_.getParam("/RaisimManagerRos/terrain_path", terrainFile);
        nh_.getParam("/RaisimManagerRos/max_height", max_height_);

        if (cfg["world_type"].as<std::string>() == "load from png") setTerrain(terrainFile);

        // Initialize publishers
        pointCloudPub_ = nh_.advertise<sensor_msgs::PointCloud2>("point_cloud", 1, true);
        cheatGridMapPub_ = nh_.advertise<grid_map_msgs::GridMap>("grid_map", 1, true);
        cheatOdomPub_ = nh_.advertise<nav_msgs::Odometry>("/perceptive/Odometry", 1, true);

        // Initialize timers
        pointCloudTimer_ =
            nh_.createTimer(ros::Duration(1.0 / pointCloudFrequency_), &RaisimManagerRos::publishPointCloud, this);
        cheatGridMapTimer_ =
            nh_.createTimer(ros::Duration(1.0 / cheatGridMapFrequency_), &RaisimManagerRos::publishCheatGridMap, this);
        cheatOdomTimer_ =
            nh_.createTimer(ros::Duration(1.0 / cheatOdomFrequency_), &RaisimManagerRos::publishCheatOdom, this);
    }

   private:
    ros::NodeHandle nh_;
    ros::Publisher pointCloudPub_;
    ros::Publisher cheatGridMapPub_;
    ros::Publisher cheatOdomPub_;
    tf2_ros::TransformBroadcaster tfBroadcaster_;

    ros::Timer pointCloudTimer_;
    ros::Timer cheatGridMapTimer_;
    ros::Timer cheatOdomTimer_;

    // Frequencies for each message type
    double pointCloudFrequency_ = 10.0;   // 10 Hz
    double cheatGridMapFrequency_ = 1.0;  // 1 Hz
    double cheatOdomFrequency_ = 200.0;   // 200 Hz

    static std::string getTerrainFile(ros::NodeHandle nh) {
        std::string wukong4HWPath, terrainFile;
        nh.getParam("/wukong4_hw/wukong4HWPath", wukong4HWPath);
        terrainFile = wukong4HWPath + "/simulator/config/course_config.yaml";
        return terrainFile;
    }

    void publishPointCloud(const ros::TimerEvent&) {
        if(pointCloud_!=nullptr){
            // 获取 LIDAR 数据
            pcl::PointCloud<pcl::PointXYZRGB> cloud;
            cloud = getLidarData();

            // 将 LIDAR 数据转换为 PointCloud2 消息
            sensor_msgs::PointCloud2 pointCloudMsg;
            pcl::toROSMsg(cloud, pointCloudMsg); 
            pointCloudMsg.header.stamp = ros::Time::now();
            pointCloudMsg.header.frame_id = "SACRUM";

            // publish PointCloud2 消息
            pointCloudPub_.publish(pointCloudMsg);
        }
    }

    pcl::PointCloud<pcl::PointXYZRGB> getLidarData() {
        std::lock_guard<std::mutex> lock(pointsInBaseMutex_);
        pcl::PointCloud<pcl::PointXYZRGB> points;
        for (int i = 0; i < pointsInBase.size(); i++) {
            pcl::PointXYZRGB point;
            point.x = pointsInBase[i](0);
            point.y = pointsInBase[i](1);
            point.z = pointsInBase[i](2);
            uint32_t rgb = (static_cast<uint32_t>(pointCloud_->color[i][0] * 255) << 16 |
                            static_cast<uint32_t>(pointCloud_->color[i][1] * 255) << 8 |
                            static_cast<uint32_t>(pointCloud_->color[i][2] * 255));
            point.rgb = *reinterpret_cast<float*>(&rgb);
            points.push_back(point);
        }
        return points;
    }

    void publishCheatGridMap(const ros::TimerEvent&) {
        grid_map_msgs::GridMap gridMapMsgs;
        // 生成或获取当前的 GridMap 数据
        // 这里需要根据你的实际情况生成或获取 GridMap 数据

        cheatGridMapPub_.publish(gridMapMsgs);
    }

    void publishCheatOdom(const ros::TimerEvent&) {
        // TODO 这里应该上锁
        nav_msgs::Odometry odomMsgs;
        odomMsgs.header.stamp = ros::Time::now();
        odomMsgs.header.frame_id = "world";
        odomMsgs.child_frame_id = "SACRUM";
        odomMsgs.pose.pose.position.x = gc_[0];
        odomMsgs.pose.pose.position.y = gc_[1];
        odomMsgs.pose.pose.position.z = gc_[2];
        odomMsgs.pose.pose.orientation.w = gc_[3];
        odomMsgs.pose.pose.orientation.x = gc_[4];
        odomMsgs.pose.pose.orientation.y = gc_[5];
        odomMsgs.pose.pose.orientation.z = gc_[6];
        odomMsgs.twist.twist.linear.x = gv_[0];
        odomMsgs.twist.twist.linear.y = gv_[1];
        odomMsgs.twist.twist.linear.z = gv_[2];
        odomMsgs.twist.twist.angular.x = gv_[3];
        odomMsgs.twist.twist.angular.y = gv_[4];
        odomMsgs.twist.twist.angular.z = gv_[5];

        cheatOdomPub_.publish(odomMsgs);

        // Publish the tf transform
        geometry_msgs::TransformStamped transformStamped;
        transformStamped.header.stamp = ros::Time::now();
        transformStamped.header.frame_id = "world";
        transformStamped.child_frame_id = "SACRUM";
        transformStamped.transform.translation.x = gc_[0];
        transformStamped.transform.translation.y = gc_[1];
        transformStamped.transform.translation.z = gc_[2];
        transformStamped.transform.rotation.w = gc_[3];
        transformStamped.transform.rotation.x = gc_[4];
        transformStamped.transform.rotation.y = gc_[5];
        transformStamped.transform.rotation.z = gc_[6];

        // tfBroadcaster_.sendTransform(transformStamped);
    }

    // these should be read from rosparam
    const std::string elevationLayer_{"elevation"}, frameId_{"odom"};
    double resolution_ = 0.04, max_height_ = 0;

    void setTerrain(const std::string& filePath) {
        // TODO
        // 这里可以尝试去删除已有地形，但是能保证RaisimManager没有设置地形也行
        std::cout << "[RaisimManagerRos] loading height map from " + filePath << std::endl;
        auto gridMap =
            convex_plane_decomposition::loadGridmapFromImage(filePath, elevationLayer_, frameId_, resolution_, max_height_);
        grid_map_msgs::GridMap gridMapMsgs;
        grid_map::GridMapRosConverter::toMessage(gridMap, gridMapMsgs);
        grid_map_msgs::GridMapConstPtr gridMapMsgsConstPtr(new ::grid_map_msgs::GridMap(gridMapMsgs));
        auto raisimHeightmap = ocs2::RaisimHeightmapRosConverter::convertGridmapToHeightmap(gridMapMsgsConstPtr);
        world_->addHeightMap(raisimHeightmap.get());
    }
};