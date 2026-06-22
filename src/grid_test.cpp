#include "grid_test.hpp"
#include <ros/ros.h>
#include <iostream>

GridMaker::GridMaker(ros::NodeHandle &n,
                     const std::string &uavName,
                     double x_size_m,
                     double y_size_m,
                     double z_size_m,
                     int origin_x_cells,
                     int origin_y_cells,
                     int origin_z_cells,
                     double res_m)
    : n_(n),
      uavName_(uavName),
      size_x_m(x_size_m),
      size_y_m(y_size_m),
      size_z_m(z_size_m),
      map_res_m(res_m)
{
    // Рассчитаем число ячеек сетки
    rows_ = static_cast<int>(x_size_m / map_res_m);
    cols_ = static_cast<int>(y_size_m / map_res_m);
    layers_ = static_cast<int>(z_size_m / map_res_m);

    grid_ = std::vector<double>(rows_ * cols_ * layers_);

    rosNodeInit();

    ROS_INFO("grid is ready");
    std::cout << grid_.size() << std::endl;
}

double &GridMaker::operator()(int row, int col, int layer)
{
    if (row >= 0 || row < rows_)
    {
        if (col >= 0 || col < cols_)
        {

            if (layer >= 0 || layer < layers_)
            {
                int pose{0}; // переменная , хранящая значение позиции элемента в одномерном векторе

                pose = (layer * rows_ * cols_) + (row * cols_) + col;

                return this->grid_[pose];
                // ROS_ERROR("index LAYER number is out of bounds");
                // throw std::out_of_range("Layer index out of bounds");
            }

            // ROS_ERROR("index COL number is out of bounds");
            // throw std::out_of_range("Col index out of bounds");
        }

        // ROS_ERROR("index ROW number is out of bounds");
        // throw std::out_of_range("Row index out of bounds");
    }
}

void GridMaker::print()
{
    for (size_t row = 0; row < rows_; row++)
    {
        for (size_t col = 0; col < cols_; col++)
        {
            // for (size_t layer = 0; layer < layers_; layer++)
            //{
            double n = this->grid_[(1 * rows_ * cols_) + (row * cols_) + col];
            std::cout << n << "  ";
            //}
        }
        std::cout << std::endl;
    }
}

int GridMaker::getSizeX() const
{
    return rows_;//static_cast<int>(std::ceil(size_x_m / map_res_m));
}

int GridMaker::getSizeY() const
{
    return cols_; //static_cast<int>(std::ceil(size_y_m / map_res_m));
}

int GridMaker::getSizeZ() const
{
    return layers_; //static_cast<int>(std::ceil(size_z_m / map_res_m));
}

void GridMaker::rosNodeInit()
{
    // Подписываемся на состояние и положение БЛА
    // stateSub_ = n_.subscribe<mavros_msgs::State>("/mavros/state", 10, &UavController::uavStateCallback, this);

    // Инициализация подписки на топик реального положения ЛА
    // localPositionSub_ = n_.subscribe<geometry_msgs::PoseStamped>("mavros/local_position/pose", 1, &UavController::realPositionCallback, this);

    // Инициализируем publisher для целевого состояния ЛА
    // setPointPub_ = n_.advertise<mavros_msgs::PositionTarget>("mavros/setpoint_raw/local", 10);

    // Создаём publisher для публикации положения по данным камеры
    // setPosePub_ = n_.advertise<geometry_msgs::PoseStamped>("/mavros/vision_pose/pose", 10);

    // Создаём publisher для публикации скорости
    // setVelPub_ = n_.advertise<geometry_msgs::TwistStamped>("/mavros/setpoint_velocity/cmd_vel", 10);
}