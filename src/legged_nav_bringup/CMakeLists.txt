cmake_minimum_required(VERSION 3.16)
project(legged_nav_bringup LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

add_compile_options(-Wall -Wextra -Wpedantic)
if(CMAKE_BUILD_TYPE STREQUAL "Release")
  add_compile_options(-O3)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(terrain_elevation_mapping REQUIRED)
find_package(nav2_terrain_plugins REQUIRED)
find_package(footstep_feasibility REQUIRED)

add_executable(terrain_nav_benchmark_runner
  src/benchmark_runner.cpp
)

target_link_libraries(terrain_nav_benchmark_runner
  Eigen3::Eigen
  terrain_elevation_mapping::terrain_elevation_mapping_core
  nav2_terrain_plugins::nav2_terrain_plugins_core
  footstep_feasibility::footstep_feasibility_core
)

install(TARGETS terrain_nav_benchmark_runner
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
