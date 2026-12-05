cmake_minimum_required(VERSION 3.8)
project(ultra_map_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

include_directories(include)

add_executable(ultra_mapper_node src/ultra_mapper_node.cpp)
ament_target_dependencies(ultra_mapper_node 
  rclcpp 
  geometry_msgs 
  std_msgs 
  sensor_msgs 
  nav_msgs 
  tf2 
  tf2_geometry_msgs
)

add_executable(ultra_nav_node src/ultra_nav_node.cpp)
ament_target_dependencies(ultra_nav_node 
  rclcpp 
  geometry_msgs 
  std_msgs 
  sensor_msgs 
  nav_msgs 
  tf2 
  tf2_geometry_msgs
)

install(TARGETS
  ultra_mapper_node
  ultra_nav_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config
  urdf
  worlds
  rviz
  web
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
