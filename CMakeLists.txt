cmake_minimum_required(VERSION 3.5)
project(egocircle)

# Enable C++14 for ROS2 (C++14 is default in ROS2)
# add_compile_options(-std=c++14)

# Find ament and ros2 dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)

# If you have dynamic reconfigure cfg files in ROS2, you'll need to generate them as well
# You can use ros2 dynamic reconfigure feature, but it's a bit different, so be careful.

# Add the dynamic reconfigure configuration
# Uncomment this part if you're still planning to use dynamic reconfigure in ROS2
# rosidl_generate_interfaces(${PROJECT_NAME}
#   "cfg/egocircle.cfg"
#   DEPENDENCIES std_msgs
# )

# Specify additional locations of header files
include_directories(
  include
  ${rclcpp_INCLUDE_DIRS}
)

# Add library target
add_library(${PROJECT_NAME} src/ego_circle.cpp)
ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  geometry_msgs
  nav_msgs
  pcl_ros
  pcl_conversions
  sensor_msgs
  tf2_ros
  tf2_sensor_msgs
  visualization_msgs
)
target_link_libraries(${PROJECT_NAME}
  Eigen3::Eigen
)

# Add executable target
add_executable(${PROJECT_NAME}_node src/ego_circle_node.cpp)
ament_target_dependencies(${PROJECT_NAME}_node
  rclcpp
  geometry_msgs
  nav_msgs
  pcl_ros
  pcl_conversions
  sensor_msgs
  tf2_ros
  tf2_sensor_msgs
  visualization_msgs
)

# Link libraries to the executable
target_link_libraries(${PROJECT_NAME}_node
  ${PROJECT_NAME}
)

# Install targets
install(
  DIRECTORY include/
  DESTINATION share/${PROJECT_NAME}/include
)

install(
  TARGETS ${PROJECT_NAME}_node ${PROJECT_NAME}
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_dependencies(rclcpp 
  geometry_msgs 
  nav_msgs 
  pcl_ros 
  pcl_conversions 
  sensor_msgs 
  tf2_ros 
  tf2_sensor_msgs 
  visualization_msgs 
)
ament_package()

