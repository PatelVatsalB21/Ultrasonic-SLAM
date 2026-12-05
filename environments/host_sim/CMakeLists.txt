# Host-side test harness — CMake FALLBACK (PlatformIO `native` env is now primary;
# see ../platformio.ini). Both build the SAME source: ../src/host_main.cpp.
# Plain CMake + a C++17 compiler — NO ROS, NO Gazebo.
#
#   cmake -B build && cmake --build build
#   ./build/ultra_host_sim
#
# As the core is extracted (docs/10 Phase 1), its .cpp files are added to
# CORE_SOURCES below and the harness starts driving the real algorithm.

cmake_minimum_required(VERSION 3.16)
project(ultra_host_sim CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)

# Core implementation sources — empty for now (scaffolding only). Append as extracted:
#   set(CORE_SOURCES ../core/ultra_grid.cpp ../core/ultra_mapper_core.cpp ...)
set(CORE_SOURCES ../src/ultra_api.cpp)

add_executable(ultra_host_sim ../src/host_main.cpp ${CORE_SOURCES})
target_include_directories(ultra_host_sim PRIVATE ../core)
