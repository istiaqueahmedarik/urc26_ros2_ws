cmake_minimum_required(VERSION 3.8)
project(ground_filter)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED)

include_directories(${PCL_INCLUDE_DIRS})

add_executable(ground_filter_node src/ground_filter_node.cpp)

ament_target_dependencies(ground_filter_node
  rclcpp
  sensor_msgs
  pcl_ros
  pcl_conversions
)

target_link_libraries(ground_filter_node ${PCL_LIBRARIES})

install(TARGETS ground_filter_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
