cmake_minimum_required(VERSION 3.16)
project(terrain_elevation_mapping LANGUAGES CXX)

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
find_package(OpenMP QUIET)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(terrain_nav_msgs REQUIRED)

find_package(grid_map_ros QUIET)
find_package(grid_map_msgs QUIET)

add_library(terrain_elevation_mapping_core SHARED
  src/terrain_map.cpp
  src/elevation_mapper.cpp
  src/traversability_analyzer.cpp
)

target_include_directories(terrain_elevation_mapping_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(terrain_elevation_mapping_core PUBLIC
  Eigen3::Eigen
)

if(OpenMP_CXX_FOUND)
  target_link_libraries(terrain_elevation_mapping_core PRIVATE OpenMP::OpenMP_CXX)
endif()

add_library(terrain_map_ros_adapter SHARED
  src/grid_map_converter.cpp
)

target_include_directories(terrain_map_ros_adapter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(terrain_map_ros_adapter PUBLIC
  terrain_elevation_mapping_core
)

ament_target_dependencies(terrain_map_ros_adapter PUBLIC
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  terrain_nav_msgs
)

if(grid_map_ros_FOUND AND grid_map_msgs_FOUND)
  target_compile_definitions(terrain_map_ros_adapter PUBLIC HAVE_GRID_MAP=1)
  ament_target_dependencies(terrain_map_ros_adapter PUBLIC grid_map_ros grid_map_msgs)
endif()

add_executable(elevation_mapper_node
  src/elevation_mapper_node.cpp
)

target_link_libraries(elevation_mapper_node
  terrain_elevation_mapping_core
  terrain_map_ros_adapter
)

ament_target_dependencies(elevation_mapper_node
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_eigen
  tf2_geometry_msgs
  tf2_sensor_msgs
  terrain_nav_msgs
)

install(TARGETS
  terrain_elevation_mapping_core
  terrain_map_ros_adapter
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS elevation_mapper_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_elevation_mapper test/test_elevation_mapper.cpp)
  if(TARGET test_elevation_mapper)
    target_link_libraries(test_elevation_mapper terrain_elevation_mapping_core)
  endif()

  ament_add_gtest(test_traversability_analyzer test/test_traversability_analyzer.cpp)
  if(TARGET test_traversability_analyzer)
    target_link_libraries(test_traversability_analyzer terrain_elevation_mapping_core)
  endif()
endif()

ament_export_include_directories(include)
ament_export_libraries(terrain_elevation_mapping_core terrain_map_ros_adapter)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 terrain_nav_msgs rclcpp sensor_msgs nav_msgs geometry_msgs)
ament_package()
