#ifndef OCTOTEST_HPP
#define OCTOTEST_HPP


#include <ros/ros.h>
#include "lidar_control.hpp"
#include <octomap/octomap.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <sensor_msgs/PointCloud2.h>

class OctoTest
{   
public:
    OctoTest(ros::NodeHandle &n, const std::string &uavName = "mavros"); // конструктор класса
    //Открытые члены класса
    void lidar_control();                         //метод для работы с лидаром
    void publishOctomap();    
    
private:
    // Закрытые члены класса
    ros::NodeHandle &n_;

    std::string uavName_;

    LidarControl lidarControl;

    // Подписки и паблишеры
    ros::Subscriber pointCloudSub_;
    ros::Publisher octomapPub_;
    ros::Subscriber localPositionSub_;

    geometry_msgs::PoseStamped currentPoseLocal_;  // объект сообщения о положении и ориентации

    // OctoMap
    std::unique_ptr<octomap::OcTree> octree_;

    // Для преобразования PCL
    pcl::PointCloud<pcl::PointXYZ>::Ptr pclCloud_;

    void rosNodeInit();

    void realPositionCallback(const geometry_msgs::PoseStamped::ConstPtr &currentPoseLocal);

    void pointCloudCallback(const sensor_msgs::PointCloud2::ConstPtr& msg);

    
};

#endif