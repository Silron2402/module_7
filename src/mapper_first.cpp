#include "mapper_first.hpp"
#include <iostream>
#include <pcl/io/pcd_io.h>
#include "grid_test.hpp"
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

/*PointCloudMapper::PointCloudMapper(ros::NodeHandle& nh)
    : tf_buffer_(std::make_shared<tf2_ros::Buffer>(ros::Duration(10))),
      tf_listener_(std::make_shared<tf2_ros::TransformListener>(*tf_buffer_)),
      accumulated_map_(new pcl::PointCloud<pcl::PointXYZ>)
{
    // Подписываемся на топик с облаком точек от датчика
    cloud_sub_ = nh.subscribe("/depth_camera/points", 1, &PointCloudMapper::cloudCallback, this);
    // Публикуем накопленную карту
    map_pub_ = nh.advertise<sensor_msgs::PointCloud2>("/map_cloud", 1);

    // Пробуем загрузить существующую карту
    if (pcl::io::loadPCDFile<pcl::PointXYZ>(map_file_path_, *accumulated_map_) == -1) {
        ROS_WARN("Не удалось загрузить существующую карту из %s. Будет создана новая.", map_file_path_.c_str());
        accumulated_map_->clear();
    } else {
        ROS_INFO("Успешно загружена карта из %s", map_file_path_.c_str());
    }
}*/

//конструктор класса
Mapper3D::Mapper3D(ros::NodeHandle &n,
                   const std::string &uavName)
    : n_(n),
      uavName_(uavName),
      lidarControl(n),
      grid3D(nullptr)
      //size_x_m(x_size_m),
      //size_y_m(y_size_m),
      //size_z_m(z_size_m),
      //map_res_m(res_m)
{
    rosNodeInit();
}

//метод запускает лидар, публикующий сырые данные в виде точек
void Mapper3D::lidar_control()
{
    lidarControl.dataGetter();
}

//метод создает сетку с заданными параметрами, которая хранится в виде одномерного вектора
void Mapper3D::create_mesh(
              double x_size_m,  // размер по X в метрах
              double y_size_m,  // размер по Y в метрах
              double z_size_m,  // размер по Z в метрах
              int origin_x_cells,  // позиция начала отсчёта по X в ячейках
              int origin_y_cells,  // позиция начала отсчёта по Y в ячейках
              int origin_z_cells,  // позиция начала отсчёта по Z в ячейках
              double res_m)      // разрешение сетки (размер ячейки) в метрах
{
    // Создание экземпляра класса GridMaker
    if (!grid3D) {
        grid3D = std::make_unique<GridMaker>(
            n_,
            uavName_,
            x_size_m,
            y_size_m,
            z_size_m,
            origin_x_cells,
            origin_y_cells,
            origin_z_cells,
            res_m);

        // Сохраняем все параметры в поля класса
        origin_x_m_ = origin_x_cells * res_m;
        origin_y_m_ = origin_y_cells * res_m;
        origin_z_m_ = origin_z_cells * res_m;
        resolution_m_ = res_m;
        origin_x_cells_ = origin_x_cells;
        origin_y_cells_ = origin_y_cells;
        origin_z_cells_ = origin_z_cells; 

        ROS_INFO("Grid created on demand in create_mesh()");
        ROS_INFO("center cell (%d, %d, %d)",
             origin_x_cells, origin_y_cells, origin_z_cells);
        ROS_INFO("coordinates of center(%.2f, %.2f, %.2f)",
             origin_x_m_, origin_y_m_, origin_z_m_);
    }

}

//вывод сетки
void Mapper3D::print_mesh()
{
    grid3D->print();
}

//установка значения в ячейку по номеру элемента
void Mapper3D::set_value(int row, int col, int layer, double value)
{
    grid3D->operator()(row,col,layer) = value;
}

//получение значения по номеру элемента
double Mapper3D::getVoxelValue(int row, int col, int layer) const
{
    //double result = grid3D->operator()(row,col,layer).value;
    return grid3D->operator()(row,col,layer);
}

//установка значений по координатам в метрах
void Mapper3D::set_value_meters(
    double x_coord,
    double y_coord,
    double z_coord,
    double value)
{
    // Вычисляем индексы ячеек
    int cell_x = static_cast<int>(std::floor((x_coord - origin_x_m_) / resolution_m_));
    int cell_y = static_cast<int>(std::floor((y_coord - origin_y_m_) / resolution_m_));
    int cell_z = static_cast<int>(std::floor((z_coord - origin_z_m_) / resolution_m_));

    if (cell_x < 0 || cell_x >= grid3D->getSizeX() ||
        cell_y < 0 || cell_y >= grid3D->getSizeY() ||
        cell_z < 0 || cell_z >= grid3D->getSizeZ())
        {
            ROS_INFO("Index is out of bounds");
        }
    else 
    { 

    set_value(cell_x, cell_y, cell_z, value);

    ROS_INFO("Set value %.2f at coordinates (%.2f, %.2f, %.2f) -> cell (%d, %d, %d)",
             value, x_coord, y_coord, z_coord, cell_x, cell_y, cell_z);
    }
}

//получение значений по координатам в метрах
double Mapper3D::get_value_meters(double x_coord, double y_coord, double z_coord) const
{
    // Вычисляем индексы ячеек
   
    int cell_x = static_cast<int>(std::floor((x_coord - origin_x_m_) / resolution_m_));
    int cell_y = static_cast<int>(std::floor((y_coord - origin_y_m_) / resolution_m_));
    int cell_z = static_cast<int>(std::floor((z_coord - origin_z_m_) / resolution_m_));
    
    if (cell_x < 0 || cell_x >= grid3D->getSizeX() ||
        cell_y < 0 || cell_y >= grid3D->getSizeY() ||
        cell_z < 0 || cell_z >= grid3D->getSizeZ())
        {
            ROS_INFO("Index is out of bounds");
            return -1;
        }
    else 
    { 
        return getVoxelValue(cell_x,cell_y,cell_z);
    }
}

//очистка сетки (установка нулей в переменную value)
void Mapper3D::clear_mesh()
{
    set_ones(0.0);
}

//установка заданных значений во все элементы сетки
void Mapper3D::set_ones(double val)
{
     if (!grid3D) {
        ROS_WARN("Grid not initialized. Nothing to clear.");
        return;
    }

    int size_x = grid3D->getSizeX();
    int size_y = grid3D->getSizeY();
    int size_z = grid3D->getSizeZ();

    for (int x = 0; x < size_x; ++x) {
        for (int y = 0; y < size_y; ++y) {
            for (int z = 0; z < size_z; ++z) {
                grid3D->operator()(x, y, z) = val;
            }
        }
    }

    ROS_INFO("All values are set to %.2f", val);
}

void Mapper3D::get_values_from_lidar()
{
    // Создаём облако точек PCL
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(lidarData_, *cloud);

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

    for (const auto& point : cloud->points) 
    {
        if (std::isnan(point.x) || std::isnan(point.y) || std::isnan(point.z))
            continue;

        // Вращаем точку
        double rotated_x = R[0][0] * point.x + R[0][1] * point.y + R[0][2] * point.z;
        double rotated_y = R[1][0] * point.x + R[1][1] * point.y + R[1][2] * point.z;
        double rotated_z = R[2][0] * point.x + R[2][1] * point.y + R[2][2] * point.z;

        // Переводим в мировые координаты
        double worldX = uavX + rotated_x + 0 * origin_x_m_;
        double worldY = uavY + rotated_y + 0 * origin_y_m_;
        double worldZ = uavZ + rotated_z + 0 * origin_z_m_;

         ROS_INFO("world coordinates (%.2f, %.2f, %.2f)",
                         worldX, worldY, worldZ);

        ROS_INFO("bla coordinates (%.2f, %.2f, %.2f)",
                         uavX, uavY, uavZ);

        //world_points.emplace_back(worldX, worldY, worldZ);

        if (worldZ >= 0.2)
        {
        set_value_meters(worldX,
                         worldY,
                         worldZ,
                         10);
        }
        //ROS_INFO(" Done");

    }




}

bool Mapper3D::save_mesh_to_pcd(const std::string &filename) const
{
    if (!grid3D) {
        ROS_WARN("Grid not initialized. Nothing to save.");
        return false;
    }

    // Создаём облако точек для сохранения
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);

    int size_x = grid3D->getSizeX();
    int size_y = grid3D->getSizeY();
    int size_z = grid3D->getSizeZ();

    for (int x = 0; x < size_x; ++x) {
        for (int y = 0; y < size_y; ++y) {
            for (int z = 0; z < size_z; ++z) {
                double value = grid3D->operator()(x, y, z);
                // Сохраняем только ячейки с ненулевым значением
                if (value > 0.0) {
                    pcl::PointXYZ point;
                    // Переводим индексы ячеек в мировые координаты
                    point.x = origin_x_m_ + x * resolution_m_;
                    point.y = origin_y_m_ + y * resolution_m_;
                    point.z = origin_z_m_ + z * resolution_m_;
                    cloud->points.push_back(point);
                }
            }
        }
    }

    cloud->width = cloud->points.size();
    cloud->height = 1;
    cloud->is_dense = true;

    // Сохраняем в PCD‑файл
    if (pcl::io::savePCDFileASCII(filename, *cloud) == 0) {
        ROS_INFO("Grid saved to PCD file: %s", filename.c_str());
        return true;
    } else {
        ROS_ERROR("Failed to save grid to PCD file: %s", filename.c_str());
        return false;
    }
}

// метод для настройки ROS-публикаций и подписок.
void Mapper3D::rosNodeInit()
{
    // Инициализация подписки на топик реального положения ЛА
    localPositionSub_ = n_.subscribe<geometry_msgs::PoseStamped>(
        "mavros/local_position/pose", 1, &Mapper3D::realPositionCallback, this);

    // Подписка на облако точек с лидара
    pointCloudSub_ = n_.subscribe<sensor_msgs::PointCloud2>(
        "/point_cloud", 1, &Mapper3D::pointCloudCallback, this);

    // Паблишер для pointCloud2 для RViz
    //pointcloud_pub_ = n_.advertise<sensor_msgs::PointCloud2>("processed_pointcloud", 10);
    //octomapPub_ = n_.advertise<octomap_msgs::Octomap>("octomap", 1);
    //octomapPub_ = n_.advertise<nav_msgs::OccupancyGrid>("octomap", 1);

    ROS_INFO("OctoTest initialized, waiting for point cloud data...");

}

// метод для обработки реального положения БЛА
void Mapper3D::realPositionCallback(const geometry_msgs::PoseStamped::ConstPtr &currentPoseLocal)
{
   currentPoseLocal_ = *currentPoseLocal;
}

void Mapper3D::pointCloudCallback(const sensor_msgs::PointCloud2::ConstPtr &msg)
{
   lidarData_ = *msg;
   get_values_from_lidar(); // Вызываем обработку данных
    /*sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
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

    tf::Matrix3x3 R(q);*/

    //формируем вектор с точками
    //std::vector<std::tuple<double, double, double>> world_points;
    /*// Создаём новое облако точек для публикации
    sensor_msgs::PointCloud2 processed_cloud;

    processed_cloud.header = msg->header;    // копируем заголовок (время, frame_id)
    processed_cloud.header.frame_id = "map"; // устанавливаем целевую систему координат
    processed_cloud.height = 1;
    processed_cloud.is_dense = false;

    // Копируем описание полей из исходного облака
    processed_cloud.fields = msg->fields;

    // Рассчитываем размер данных
    size_t num_points = 0;
    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
    {
        if (!std::isnan(*iter_x) && !std::isnan(*iter_y) && !std::isnan(*iter_z))
        {
            num_points++;
        }
    }

    // Устанавливаем параметры нового облака
    processed_cloud.width = num_points;
    processed_cloud.point_step = 16; // 4 байта на X, Y, Z, intensity (если есть)
    processed_cloud.row_step = processed_cloud.point_step * num_points;
    processed_cloud.data.resize(processed_cloud.row_step);

    // Сбрасываем итераторы
    iter_x = sensor_msgs::PointCloud2ConstIterator<float>(*msg, "x");
    iter_y = sensor_msgs::PointCloud2ConstIterator<float>(*msg, "y");
    iter_z = sensor_msgs::PointCloud2ConstIterator<float>(*msg, "z");

    // Заполняем данные
    uint8_t *data_ptr = &processed_cloud.data[0];
    size_t point_idx = 0;*/

    /*for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
    {
        if (std::isnan(*iter_x) || std::isnan(*iter_y) || std::isnan(*iter_z))
            continue;

        double local_x = *iter_x;
        double local_y = *iter_y;
        double local_z = *iter_z;

        // Вращаем точку
        double rotated_x = R[0][0] * local_x + R[0][1] * local_y + R[0][2] * local_z;
        double rotated_y = R[1][0] * local_x + R[1][1] * local_y + R[1][2] * local_z;
        double rotated_z = R[2][0] * local_x + R[2][1] * local_y + R[2][2] * local_z;

        // Переводим в мировые координаты
        double worldX = uavX + rotated_x;
        double worldY = uavY + rotated_y;
        double worldZ = uavZ + rotated_z;

        //world_points.emplace_back(worldX, worldY, worldZ);

        set_value_meters(worldX,
                         worldY,
                         worldZ,
                         1);
        ROS_INFO(" Done");

        // Копируем данные в буфер
        /*memcpy(data_ptr + point_idx * processed_cloud.point_step, &worldX, sizeof(float));
        memcpy(data_ptr + point_idx * processed_cloud.point_step + 4, &worldY, sizeof(float));
        memcpy(data_ptr + point_idx * processed_cloud.point_step + 8, &worldZ, sizeof(float));

        point_idx++;
    }

    // Публикуем обработанное облако точек
    //pointcloud_pub_.publish(processed_cloud);
    //ROS_INFO("Published processed PointCloud2 with %zu points", num_points);

    /*octree_->insertPointCloud(octoCloud, octomap::point3d(uavX, uavY, uavZ));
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
    }*/
}
/*
bool Mapper3D::set_value_meters_safe(
    double x_coord, double y_coord, double z_coord, double value)
{
    if (!grid3D) return false;

    int cell_x = static_cast<int>(std::floor((x_coord - origin_x_m_) / resolution_m_));
    int cell_y = static_cast<int>(std::floor((y_coord - origin_y_m_) / resolution_m_));
    int cell_z = static_cast<int>(std::floor((z_coord - origin_z_m_) / resolution_m_));

    // Проверка границ сетки
    if (cell_x < 0 || cell_x >= grid3D->getSizeX() ||
        cell_y < 0 || cell_y >= grid3D->getSizeY() ||
        cell_z < 0 || cell_z >= grid3D->getSizeZ()) {
        return false;
    }

    grid3D->operator()(cell_x, cell_y, cell_z).value = value;
    return true;
}*/
