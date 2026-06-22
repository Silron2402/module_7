#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include "flight_controller.hpp"
#include <mavros_msgs/State.h>
#include <vector>

int main(int argc, char **argv)
{
    // Инициализация ноды и регистрация ее в master node
    // с именем uav_controller_node
    ros::init(argc, argv, "uav_controller_node");

    // cоздаем экземпляр класса ноды
    ros::NodeHandle n;

    ros::Rate rate(30);

    // создаем экземпляр класса системы управления БЛА
    uav_controller::UavController controller(n);

    //Выполним арминг дрона  
    controller.arm(true);
      

    // Немного ждем пока сообщения начнут приходить на автопилот
    //ros::Rate rate(1.0);
    rate.sleep();

   // mapper.startVisualization();  // Запуск потока визуализации

    //int k = 0;
    //while (k < 5)

     //Зададим высоту взлета дрона
    double target_altitude = 2;
    //Выполним взлет дрона
    controller.do_takeoff(target_altitude);
   

    while (ros::ok())
    {
        // Делаем шаг системы
       // controller.run();
        
        //controller.mymap();
        //mapper.send_visualization();
        //visualizer.startVisualization();  // запускаем поток мониторинга
        
        ros::spinOnce();
        rate.sleep();
        //k++;
    }



    return 0;
};