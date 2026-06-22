#ifndef GRID_TEST_HPP
#define GRID_TEST_HPP

#include <ros/ros.h>
#include <vector>


struct Voxel
{
    double value = 0.0;
    double r = 0.0; // красный
    double g = 1.0; // зелёный
    double b = 0.0; // синий
    double a = 0.7; // прозрачность
};

class GridMaker
{
public:
    GridMaker(ros::NodeHandle &n,
              const std::string &uavName = "mavros",
              double x_size_m = 50.0,
              double y_size_m = 50.0,
              double z_size_m = 10.0,
              int origin_x_cells = 0,
              int origin_y_cells = 0,
              int origin_z_cells = 0,
              double res_m = 1.0);
    
    double& operator()(int row, int col, int layer);  
    
    void print();

    int getSizeX() const;

    int getSizeY() const;

    int getSizeZ() const;

private:
    // Закрытые члены класса

    std::string uavName_;

    // информация об исполняемой ноде
    ros::NodeHandle &n_;  

    // размеры сетки в метрах                               
    double size_x_m, size_y_m, size_z_m;  

    // координаты центра в метрах относительно ячейки с номерами (0, 0, 0) 
    double center_x_m, center_y_m, center_z_m;  

    // координаты ЛА в системе координат карты
    double origin_pose_x_m, origin_pose_y_m, origin_pose_z_m;

    // размеры ячейки в метрах
    double cell_size_x_m, cell_size_y_m, cell_size_z_m;  
    
    // Разрешение карты в метрах
    double map_res_m;  
    
    //Число столбцов сетки
    int cols_;
    //Число строк сетки
    int rows_;
    //Число слоев сетки
    int layers_;

    //объявляем переменную для хранения массива
    std::vector<double> grid_;


    // метод инициализации ноды
    void rosNodeInit();
};

#endif