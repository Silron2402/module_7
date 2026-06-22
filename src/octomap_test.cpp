#include "octomap_test.hpp"
#include <ros/ros.h>
#include <octomap/octomap.h>
#include <octomap_msgs/Octomap.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <nav_msgs/OccupancyGrid.h>
#include <tf/tf.h>

OctoTest::OctoTest(ros::NodeHandle &n, const std::string &uavName)
    : n_(n), uavName_(uavName), lidarControl(n),
      octree_(std::make_unique<octomap::OcTree>(0.5)), // Разрешение 10 см
      pclCloud_(new pcl::PointCloud<pcl::PointXYZ>)
{
    rosNodeInit();
}

void OctoTest::rosNodeInit()
{
    // Подписываемся на состояние и положение БЛА
    // stateSub_ = n_.subscribe<mavros_msgs::State>("/mavros/state", 10, &UavController::uavStateCallback, this);

    // Инициализация подписки на топик реального положения ЛА
    localPositionSub_ = n_.subscribe<geometry_msgs::PoseStamped>(
        "mavros/local_position/pose", 1, &OctoTest::realPositionCallback, this);

    // Подписка на облако точек с лидара
    pointCloudSub_ = n_.subscribe<sensor_msgs::PointCloud2>(
        "/point_cloud", 1, &OctoTest::pointCloudCallback, this);

    // Паблишер для OctoMap (для RViz)
    octomapPub_ = n_.advertise<octomap_msgs::Octomap>("octomap", 1);
    //octomapPub_ = n_.advertise<nav_msgs::OccupancyGrid>("octomap", 1);

    ROS_INFO("OctoTest initialized, waiting for point cloud data...");
}

void OctoTest::lidar_control()
{
    lidarControl.dataGetter();
}

void OctoTest::pointCloudCallback(const sensor_msgs::PointCloud2::ConstPtr &msg)
{
    sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");

    double uavX = 0.0, uavY = 0.0, uavZ = 0.0; // Реальная поза БЛА
    uavX = currentPoseLocal_.pose.position.x;
    uavY = currentPoseLocal_.pose.position.y;
    uavZ = currentPoseLocal_.pose.position.z;

    // Преобразуем кватернион в матрицу вращения
    tf::Quaternion q(
        currentPoseLocal_.pose.orientation.x,
        currentPoseLocal_.pose.orientation.y,
        currentPoseLocal_.pose.orientation.z,
        currentPoseLocal_.pose.orientation.w);

    tf::Matrix3x3 R(q);

    octomap::Pointcloud octoCloud;

    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
    {
        if (std::isnan(*iter_x) || std::isnan(*iter_y) || std::isnan(*iter_z))
            continue;

        // Для каждой точки:
        double local_x = *iter_x;
        double local_y = *iter_y;
        double local_z = *iter_z;

        // Вращаем точку
        double rotated_x = R[0][0] * local_x + R[0][1] * local_y + R[0][2] * local_z;
        double rotated_y = R[1][0] * local_x + R[1][1] * local_y + R[1][2] * local_z;
        double rotated_z = R[2][0] * local_x + R[2][1] * local_y + R[2][2] * local_z;

        // Затем прибавляем позицию БЛА
        double worldX = uavX + rotated_x;
        double worldY = uavY + rotated_y;
        double worldZ = uavZ + rotated_z;

        // double worldX = uavX + *iter_x;
        // double worldY = uavY + *iter_y;
        // double worldZ = uavZ + *iter_z;
        octoCloud.push_back(worldX, worldY, worldZ);
    }

    octree_->insertPointCloud(octoCloud, octomap::point3d(uavX, uavY, uavZ));
    octree_->updateInnerOccupancy();
    ROS_INFO("Updated map with points from PointCloud2");

    publishOctomap();

    if (octoCloud.size() > 0)
    {
        double minZ = std::numeric_limits<double>::max();
        double maxZ = std::numeric_limits<double>::lowest();
        for (const auto &pt : octoCloud)
        {
            if (pt.z() < minZ)
                minZ = pt.z();
            if (pt.z() > maxZ)
                maxZ = pt.z();
        }
        ROS_INFO("Point cloud Z range: [%.3f, %.3f]", minZ, maxZ);
    }
}

// метод для обработки реального положения БЛА
void OctoTest::realPositionCallback(const geometry_msgs::PoseStamped::ConstPtr &currentPoseLocal)
{
    currentPoseLocal_ = *currentPoseLocal;
}

void OctoTest::publishOctomap()
{
    if (!octree_)
        return;

    octomap_msgs::Octomap octomapMsg;
    octomapMsg.header.frame_id = "map";
    octomapMsg.header.stamp = ros::Time::now();
    octomapMsg.binary = true;
    //octomapMsg.id = octomap_msgs::Octomap::_id_type::OCTREE; // или просто 0
    octomapMsg.id = "OcTree";
    octomapMsg.resolution = octree_->getResolution();

    // Создаём поток для записи бинарных данных
    std::ostringstream oss;
    // Записываем бинарные данные дерева в поток
    octree_->writeBinaryData(oss);
    // Получаем строку из потока
    std::string s = oss.str();

    // Копируем байты в вектор int8_t (signed char) для сообщения ROS
    octomapMsg.data.resize(s.size());
    std::copy(s.begin(), s.end(), octomapMsg.data.begin());

    octomapPub_.publish(octomapMsg);
    ROS_INFO("Published Octomap (resolution: %.3f m)", octomapMsg.resolution);

    
    /*nav_msgs::OccupancyGrid grid_msg;
    grid_msg.header.frame_id = "map";
    grid_msg.header.stamp = ros::Time::now();
    grid_msg.info.resolution = 1;        // 5 см на ячейку
    grid_msg.info.width = 100;              // 100 ячеек по X
    grid_msg.info.height = 100;             // 100 ячеек по Y
    grid_msg.info.origin.position.x = -2.5; // центр сетки
    grid_msg.info.origin.position.y = -2.5;
    grid_msg.data.resize(100 * 100);
    // Заполняем данные: -1 = неизвестно, 0 = свободно, 100 = занято
    std::fill(grid_msg.data.begin(), grid_msg.data.end(), -1);
    octomapPub_.publish(grid_msg);*/
}
