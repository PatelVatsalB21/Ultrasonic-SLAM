cmake_minimum_required(VERSION 3.16)
project(ultra_map_sim LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(Threads REQUIRED)

# Resolve repository-root portable core/ (4 levels above environments/ros2_gazebo/src/ultra_map_sim)
if(NOT DEFINED ULTRA_CORE_DIR)
  get_filename_component(ULTRA_CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../../core" ABSOLUTE)
endif()

if(NOT EXISTS "${ULTRA_CORE_DIR}/include/ultra_api.h" OR NOT EXISTS "${ULTRA_CORE_DIR}/src/ultra_api.cpp")
  message(FATAL_ERROR "Cannot find portable SLAM core under ULTRA_CORE_DIR='${ULTRA_CORE_DIR}'. Pass -DULTRA_CORE_DIR=/path/to/core.")
endif()

# Build core/ cleanly without ULTRA_ENABLE_WIFI so ESP32 globals are never referenced
add_library(ultra_core STATIC "${ULTRA_CORE_DIR}/src/ultra_api.cpp")
target_include_directories(ultra_core PUBLIC "${ULTRA_CORE_DIR}/include")
target_compile_options(ultra_core PRIVATE -Wall -Wextra)

add_executable(ultra_ros_bridge_node src/ultra_ros_bridge_node.cpp)
target_include_directories(ultra_ros_bridge_node PRIVATE include "${ULTRA_CORE_DIR}/include")
target_compile_options(ultra_ros_bridge_node PRIVATE -Wall -Wextra)
ament_target_dependencies(ultra_ros_bridge_node
  ament_index_cpp
  rclcpp
  geometry_msgs
  std_msgs
  sensor_msgs
  nav_msgs
)
target_link_libraries(ultra_ros_bridge_node ultra_core Threads::Threads)

# Standalone host-compatible unit test binary for non-ROS helpers (JSON, WS codec, ROS HAL math)
if(BUILD_TESTING)
  add_executable(ultra_ros_helpers_test tests/test_ros_helpers.cpp)
  target_include_directories(ultra_ros_helpers_test PRIVATE include "${ULTRA_CORE_DIR}/include")
  target_compile_options(ultra_ros_helpers_test PRIVATE -Wall -Wextra)
  target_link_libraries(ultra_ros_helpers_test ultra_core)
  add_test(NAME ultra_ros_helpers_test COMMAND ultra_ros_helpers_test)
endif()

install(TARGETS
  ultra_ros_bridge_node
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
