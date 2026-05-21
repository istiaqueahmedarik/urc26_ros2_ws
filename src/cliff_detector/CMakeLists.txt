cmake_minimum_required(VERSION 3.8)
project(cliff_detector)

# Default to C++14 if not specified
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(PCL REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(visualization_msgs REQUIRED)
# Add the executable
add_executable(cliff_detector_node src/cliff_detector_node.cpp)

# Link ROS 2 dependencies
# This command requires find_package(ament_cmake REQUIRED) to work
ament_target_dependencies(cliff_detector_node
  rclcpp
  sensor_msgs
  pcl_conversions
  pcl_ros
  visualization_msgs
)

# Link PCL and Eigen
target_link_libraries(cliff_detector_node ${PCL_LIBRARIES})
target_include_directories(cliff_detector_node PUBLIC ${EIGEN3_INCLUDE_DIRS})

# Install the executable
install(TARGETS
  cliff_detector_node
  DESTINATION lib/${PROJECT_NAME}
)

# Crucial for ROS 2 packages
ament_package()
