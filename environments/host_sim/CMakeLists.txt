# Host-side test harness — CMake FALLBACK (PlatformIO `native` env is now primary;
# see ../../vehicles/esp32_4wd_v1/platformio.ini).
# Plain CMake + a C++17 compiler — NO ROS, NO Gazebo.
#
#   cmake -B build && cmake --build build
#   ./build/ultra_host_sim

cmake_minimum_required(VERSION 3.16)
project(ultra_host_sim CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)

add_subdirectory(../../core core_build)

add_executable(ultra_host_sim host_main.cpp)
target_include_directories(ultra_host_sim PRIVATE ../../core/src/detail .)
target_link_libraries(ultra_host_sim PRIVATE ultra_slam_core)
