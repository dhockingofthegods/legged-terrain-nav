cmake_minimum_required(VERSION 3.16)
project(footstep_feasibility LANGUAGES CXX)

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
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(terrain_nav_msgs REQUIRED)
find_package(terrain_elevation_mapping REQUIRED)
find_package(nav2_terrain_plugins REQUIRED)

add_library(footstep_feasibility_core SHARED
  src/footstep_feasibility_core.cpp
)

target_include_directories(footstep_feasibility_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(footstep_feasibility_core PUBLIC
  Eigen3::Eigen
  terrain_elevation_mapping::terrain_elevation_mapping_core
  nav2_terrain_plugins::nav2_terrain_plugins_core
)

add_executable(footstep_feasibility_node
  src/footstep_feasibility_node.cpp
)

target_link_libraries(footstep_feasibility_node
  footstep_feasibility_core
  terrain_elevation_mapping::terrain_map_ros_adapter
)

ament_target_dependencies(footstep_feasibility_node
  rclcpp
  geometry_msgs
  nav_msgs
  visualization_msgs
  tf2
  tf2_geometry_msgs
  terrain_nav_msgs
  terrain_elevation_mapping
  nav2_terrain_plugins
)

install(TARGETS footstep_feasibility_core
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS footstep_feasibility_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_footstep_feasibility test/test_footstep_feasibility.cpp)
  if(TARGET test_footstep_feasibility)
    target_link_libraries(test_footstep_feasibility footstep_feasibility_core)
  endif()
endif()

ament_export_include_directories(include)
ament_export_libraries(footstep_feasibility_core)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 terrain_elevation_mapping nav2_terrain_plugins terrain_nav_msgs)
ament_package()
