#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <iostream>
#include <pcl/visualization/pcl_visualizer.h>
#include <pcl/point_cloud.h>
#include <thread>
#include <chrono>

int main() {
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);

  if (pcl::io::loadPCDFile<pcl::PointXYZ>("/home/andrew/catkin_ws/src/module_7/src/grid_map.pcd", *cloud) == -1) {
    std::cerr << "Не удалось загрузить файл map.pcd" << std::endl;
    return -1;
  }

  std::cout << "Загружено " << cloud->points.size() << " точек." << std::endl;

  /*for (const auto& point : cloud->points) {
    std::cout << "X: " << point.x << ", Y: " << point.y << ", Z: " << point.z << std::endl;
  }*/

  // Создание визуализатора
  pcl::visualization::PCLVisualizer viewer("PCD Viewer");
  viewer.setBackgroundColor(0, 0, 0); // Чёрный фон
  viewer.addPointCloud<pcl::PointXYZ>(cloud, "sample cloud");
  viewer.setPointCloudRenderingProperties(
    pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, "sample cloud"
  );

  while (!viewer.wasStopped()) {
    viewer.spinOnce(100);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  return 0;
}