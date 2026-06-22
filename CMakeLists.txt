cmake_minimum_required(VERSION 3.0.2)
project(module_7)
set(octomap_DIR "/opt/ros/noetic/share/octomap")
set(CMAKE_CXX_STANDARD 17)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  octomap
  octomap_msgs
  roscpp
  std_msgs
  pcl_conversions
  pcl_ros
  visualization_msgs
  
)

find_package(PCL 1.8 REQUIRED)

# указываем в проекте все директории с заголовочными файлами
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${OCTOMAP_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)


catkin_package(
  INCLUDE_DIRS include      # Указываем папку с заголовочными файлами
  # Перечисляем зависимости от других catkin-пакетов
  CATKIN_DEPENDS
    roscpp
    octomap_msgs
    geometry_msgs
)

## добавляем библиотеки для сборки

#EXAMPLE
#библиотека для управления БЛА
add_library(my_control_lib STATIC src/flight_controller.cpp)

#библиотека для octomap
add_library(my_octomap_test STATIC src/octomap_test.cpp)

#библиотека для управления лидаром
add_library(lidar_control STATIC src/lidar_control.cpp)

#библиотека для формирования карты
add_library(test_mapping STATIC src/mapper_first.cpp)

#библиотека для хранения карты
add_library(grid_test STATIC src/grid_test.cpp)

#библиотека для визуализации карты
add_library(visual_test STATIC src/map_viz.cpp)



# добавляем исполняемые файлы
#новая нода для управления БЛА
add_executable(my_flight_controller_node src/flight_controller_node.cpp)
#новая нода для тестирования octomap
add_executable(my_octomap_test_node src/octomap_node_test.cpp)
#нода для создания карты
add_executable(my_map_test_node src/mapper_node.cpp)

#нода для чтения карты
add_executable(test_reader src/map_reader.cpp)


#сборка нод для запуска
# libraris link for visual navigation system
target_link_libraries(my_control_lib 
  ${catkin_LIBRARIES}
)

# библиотека для картографирования с помощью octomap
target_link_libraries(my_octomap_test 
  ${catkin_LIBRARIES}
)

#сборка ноды для запуска и управления БЛА
target_link_libraries(my_flight_controller_node
  ${catkin_LIBRARIES}
  my_control_lib
) 

#сборка ноды для запуска octomap
target_link_libraries(my_octomap_test_node
  ${catkin_LIBRARIES}
  my_octomap_test
  lidar_control
  ${PCL_LIBRARIES}           # Основные библиотеки PCL
  ${PCL_COMMON_LIBRARIES}     # PCL common
  ${PCL_IO_LIBRARIES}        # PCL I/O
  ${PCL_VISUALIZATION_LIBRARIES}  # PCL visualization

) 

#сборка нод для запуска
target_link_libraries(test_mapping 
  ${catkin_LIBRARIES}
)

#сборка ноды для создания карты
target_link_libraries(my_map_test_node 
  ${catkin_LIBRARIES}
  test_mapping
  lidar_control
  grid_test
  visual_test
) 

#сборка ноды для создания карты
target_link_libraries(test_reader 
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}           # Основные библиотеки PCL
  ${PCL_COMMON_LIBRARIES}     # PCL common
  ${PCL_IO_LIBRARIES}        # PCL I/O
  ${PCL_VISUALIZATION_LIBRARIES}  # PCL visualization
) 