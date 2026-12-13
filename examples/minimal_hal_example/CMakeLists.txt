cmake_minimum_required(VERSION 3.16)
project(minimal_hal_example CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_subdirectory(../../core core_build)

add_executable(minimal_hal_example main.cpp)
target_link_libraries(minimal_hal_example PRIVATE ultra_slam_core)
