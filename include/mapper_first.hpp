#ifndef MAPPER_HPP
#define MAPPER_HPP

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include "lidar_control.hpp"
#include <geometry_msgs/PoseStamped.h>
#include <mavros_msgs/State.h>
#include "grid_test.hpp"
#include "map_viz.hpp"

class Mapper3D
{
public:
    Mapper3D(
        ros::NodeHandle &n,
        const std::string &uavName = "mavros");

    // метод для работы с лидаром
    void lidar_control();

    //метод для создания сетки
    void create_mesh(
              double x_size_m = 50.0,  // размер по X в метрах
              double y_size_m = 50.0,  // размер по Y в метрах
              double z_size_m = 10.0,  // размер по Z в метрах
              int origin_x_cells = 0,  // позиция начала отсчёта по X в ячейках
              int origin_y_cells = 0,  // позиция начала отсчёта по Y в ячейках
              int origin_z_cells = 0,  // позиция начала отсчёта по Z в ячейках
              double res_m = 1.0);     // разрешение сетки (размер ячейки) в метрах);
    
    //метод для печати сетки 
    void print_mesh();

    //метод для установки значения элемента, если заданы координаты ячейки в единицах 
    void set_value(int col, int row, int layer, double value);

    //метод для получения значения элемента, если заданы координаты ячейки в единицах 
    double getVoxelValue(int row, int col, int layer) const;

    //метод для установки значения элемента, если заданы координаты ячейки в метрах 
    void set_value_meters(
        double x_coord = 1.0,
        double y_coord = 2.0,
        double z_coord = 5.0,
        double value = 100.0);

    //метод для получения значения элемента, если заданы координаты ячейки в метрах 
    double get_value_meters(double x_coord, double y_coord, double z_coord) const;

    void clear_mesh();

    void set_ones(double val);

    void get_values_from_lidar();

    bool save_mesh_to_pcd(const std::string& filename) const;

    //bool set_value_meters_safe(double x_coord, double y_coord, double z_coord, double value);

private:
    // имя ноды
    std::string uavName_;

    // информация об исполняемой ноде
    ros::NodeHandle &n_;

    // Экземпляр класса для управления лидаром
    LidarControl lidarControl;

    // Объект сообщения о состоянии аппарата
    mavros_msgs::State currentState_;

    // Объект сообщения о положении и ориентации
    geometry_msgs::PoseStamped currentPoseLocal_;

    // Объект сообщения от лидара
    sensor_msgs::PointCloud2 lidarData_;

    //Объявление объекта‑подписчика на положение БЛА
    ros::Subscriber localPositionSub_; 
 
    //Объявление объекта‑подписчика на облако точек от лидара
    ros::Subscriber pointCloudSub_;

    // издатель для обработанного облака точек
    ros::Publisher pointcloud_pub_; 

  
    // Экземпляр класса для работы с сеткой
    // GridMaker grid3D;

    std::unique_ptr<GridMaker> grid3D;

    double x_size_m,           // размер по X в метрах
           y_size_m,           // размер по Y в метрах
           z_size_m;           // размер по Z в метрах

    double resolution_m_;     // разрешение сетки (размер ячейки) в метрах

    double origin_x_m_;  // начало отсчёта по X в метрах
    double origin_y_m_;  // начало отсчёта по Y в метрах
    double origin_z_m_;  // начало отсчёта по Z в метрах

    int origin_x_cells_;    // позиция начала отсчёта по X в ячейках
    int origin_y_cells_;    // позиция начала отсчёта по Y в ячейках
    int origin_z_cells_;    // позиция начала отсчёта по Z в ячейках
    
    void rosNodeInit();     //метод инициализации ноды

    void realPositionCallback(const geometry_msgs::PoseStamped::ConstPtr &currentPoseLocal);

    void pointCloudCallback(const sensor_msgs::PointCloud2::ConstPtr& msg);

};

/*class PointCloudMapper {
public:
    PointCloudMapper(ros::NodeHandle& nh);
    void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& input_cloud_msg);
    void saveMap();

private:
    ros::Publisher map_pub_;
    ros::Subscriber cloud_sub_;

    // Трансформации
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // Карта
    pcl::PointCloud<pcl::PointXYZ>::Ptr accumulated_map_;
    const std::string map_file_path_ = "/home/andrew/catkin_ws/src/module_7/src/map.pcd";

    //Экземпляр класса для управления лидаром
    LidarControl lidarController;

};*/

#endif // MAPPER_HPP