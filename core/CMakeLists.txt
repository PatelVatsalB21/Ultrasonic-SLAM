cmake_minimum_required(VERSION 3.16)
project(ultra_slam_core LANGUAGES CXX)

add_library(ultra_slam_core STATIC
  "${CMAKE_CURRENT_SOURCE_DIR}/src/ultra_api.cpp"
)
add_library(ultra_slam::core ALIAS ultra_slam_core)

target_include_directories(ultra_slam_core
  PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
  PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src/detail"
)

target_compile_features(ultra_slam_core PUBLIC cxx_std_17)
