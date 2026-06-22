#include "mapper_first.hpp"
#include <signal.h>
#include <ros/ros.h>
#include <iostream>
#include "map_viz.hpp"

int main(int argc, char **argv)
{
    // Инициализация ноды и регистрация ее в master node
    // с именем mapping_node_cpp
    ros::init(argc, argv, "mapping_node_cpp");

    // cоздаем экземпляр класса ноды
    ros::NodeHandle n;

    ros::Rate rate(30);

    Mapper3D mymap(n);

    double x_size_meters, y_size_meters, z_size_meters, resolution;

    x_size_meters = 100;
    y_size_meters = 100;
    z_size_meters = 10;
    resolution = 0.5;

    int x_origin = -100, y_origin = -100, z_origin = 0;
    mymap.create_mesh(x_size_meters, y_size_meters, z_size_meters, x_origin, y_origin, z_origin, resolution);

    //Очистка сетки
    mymap.clear_mesh();

    // Создаем объект визуализатора по умолчанию
    // Параметры: цвет (RGBA), размер вокселя
    VoxelVisualizer vizualizer(n, 1.0f, 1.0f, 0.0f, 1.0f, resolution);

    ROS_INFO("point adding");

    // начальное время для отображения
    double start_time = ros::Time::now().toSec();
    double t, x1, y1, z1;
    float r,g,b,a;

    std::cout << start_time << std::endl;

    //mymap.set_ones(1);
    int size_x = x_size_meters / resolution;
    int size_y = y_size_meters / resolution;
    int size_z = z_size_meters / resolution;

     int k = 0;
    

    while (ros::ok()&& k < 2500)
    {
   
        // очистка сетки
        vizualizer.clear();

        // Запуск лидара
        mymap.lidar_control();

        
        // Делаем шаг системы
        // controller.run();
        // Добавляем тестовые точки (воксели)
        //vizualizer.add_marker(0.0, 0.0, 0.0);    // Центр
        //vizualizer.add_marker(1.0, 0.0, 0.0);    // Вправо
        //vizualizer.add_marker(0.0, 1.0, 0.0);    // Вверх
        //vizualizer.add_marker(0.0, 0.0, 1.0);    // Вперёд
        //vizualizer.add_marker(-1.0, -1.0, -1.0); // Диагональ*/

        /*t = ros::Time::now().toSec();
        t = t - start_time;

        x1 = 2 * sin(t * 2 * 3.14 * 0.5);
        y1 = 2 * cos(t * 2 * 3.14 * 0.5);
        z1 = 2 * sin(t * 2 * 3.14 * 0.5 + 3.14 / 4);

        rate.sleep();
        r = 1.0f;
         

        g = 0.0f;
        b = 0.0f;
        a = 0.7f;*/
        //ROS_INFO("coordinates (%.2f, %.2f, %.2f)",
        //                 x1, y1, z1);
        //ROS_INFO("limits (%.2f, %.2f, %.2f)",
        //                 x_size_meters, y_size_meters, z_size_meters);

        //mymap.set_value_meters(x1, y1, z1, 1.0);
        //vizualizer.add_marker_with_color(x1, y1, z1, r, g, b, a, resolution);
        
        for (int x = 0; x < size_x; ++x)
        {
            for (int y = 0; y < size_y; ++y)
            {
                for (int z = 0; z < size_z; ++z)
                {
                    double value = mymap.getVoxelValue(x, y, z);
                    if (value > 0)
                    {
                        // Преобразуем индексы ячеек в мировые координаты
                        double world_x = (x + x_origin) * resolution;
                        double world_y = (y + y_origin) * resolution;
                        double world_z = (z + z_origin) * resolution ;
                        //ROS_INFO("coordinates (%.2f, %.2f, %.2f)",
                        // world_x, world_y, world_z);

                        // Цвет зависит от значения вокселя
                        if (value > 2)
                        {
                        r = 1.0f;
                        g = 1.0f;
                        }
                        else {
                        r = 0.0f;
                        g = 1.0f;

                        }

                        
                        b = 0.0f;
                        a = 0.7f;

                        vizualizer.add_marker_with_color(world_x, world_y, world_z, r, g, b, a, resolution);
                    }
                    else
                    {
                        //ROS_INFO("something goes wrong...");
                    }
                }
            }
        }

        // controller.mymap();
        // mapper.send_visualization();
        vizualizer.send_update(); // запускаем поток мониторинга
        // vizualizer.
        // mymap.show_all_mesh();

        ros::spinOnce();
        rate.sleep();
        k++;
        ROS_INFO("iteration %5d", k );
    }

    //сохраняем сетку
    mymap.save_mesh_to_pcd("/home/andrew/catkin_ws/src/module_7/src/grid_map.pcd");

    return 0;
}
