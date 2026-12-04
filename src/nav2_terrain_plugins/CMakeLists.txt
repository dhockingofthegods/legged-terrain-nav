cmake_minimum_required(VERSION 3.16)
project(nav2_terrain_plugins LANGUAGES CXX)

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
find_package(rclcpp_lifecycle REQUIRED)
find_package(pluginlib REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(terrain_nav_msgs REQUIRED)
find_package(terrain_elevation_mapping REQUIRED)

# Pure C++ core algorithms (Hybrid A* + Legged MPPI)
add_library(nav2_terrain_plugins_core SHARED
  src/terrain_hybrid_astar_core.cpp
  src/legged_mppi_core.cpp
)

target_include_directories(nav2_terrain_plugins_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(nav2_terrain_plugins_core PUBLIC
  Eigen3::Eigen
  terrain_elevation_mapping::terrain_elevation_mapping_core
)

if(OpenMP_CXX_FOUND)
  target_link_libraries(nav2_terrain_plugins_core PRIVATE OpenMP::OpenMP_CXX)
endif()

# Nav2 pluginlib library (Costmap2D Layer, GlobalPlanner, Controller)
add_library(nav2_terrain_plugins SHARED
  src/terrain_traversability_layer.cpp
  src/terrain_hybrid_astar_planner.cpp
  src/legged_mppi_controller.cpp
)

target_include_directories(nav2_terrain_plugins PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(nav2_terrain_plugins PUBLIC
  nav2_terrain_plugins_core
  terrain_elevation_mapping::terrain_map_ros_adapter
)

ament_target_dependencies(nav2_terrain_plugins PUBLIC
  rclcpp
  rclcpp_lifecycle
  pluginlib
  nav2_core
  nav2_costmap_2d
  nav2_util
  nav_msgs
  geometry_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  terrain_nav_msgs
  terrain_elevation_mapping
)

# Custom BehaviorTree.CPP v3 nodes for legged safe recovery
add_library(nav2_legged_bt_nodes SHARED
  src/legged_bt_nodes.cpp
)

target_compile_definitions(nav2_legged_bt_nodes PRIVATE BT_PLUGIN_EXPORT)

target_include_directories(nav2_legged_bt_nodes PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(nav2_legged_bt_nodes PUBLIC
  terrain_elevation_mapping::terrain_elevation_mapping_core
  terrain_elevation_mapping::terrain_map_ros_adapter
)

ament_target_dependencies(nav2_legged_bt_nodes PUBLIC
  rclcpp
  geometry_msgs
  nav_msgs
  behaviortree_cpp_v3
  terrain_nav_msgs
  terrain_elevation_mapping
)

pluginlib_export_plugin_description_file(nav2_costmap_2d costmap_plugins.xml)
pluginlib_export_plugin_description_file(nav2_core nav2_core_plugins.xml)

install(TARGETS
  nav2_terrain_plugins_core
  nav2_terrain_plugins
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  nav2_legged_bt_nodes
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

install(FILES
  costmap_plugins.xml
  nav2_core_plugins.xml
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_hybrid_astar test/test_hybrid_astar.cpp)
  if(TARGET test_hybrid_astar)
    target_link_libraries(test_hybrid_astar nav2_terrain_plugins_core)
  endif()

  ament_add_gtest(test_legged_mppi test/test_legged_mppi.cpp)
  if(TARGET test_legged_mppi)
    target_link_libraries(test_legged_mppi nav2_terrain_plugins_core)
  endif()
endif()

ament_export_include_directories(include)
ament_export_libraries(nav2_terrain_plugins_core nav2_terrain_plugins)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  Eigen3
  nav2_core
  nav2_costmap_2d
  nav2_util
  pluginlib
  terrain_nav_msgs
  terrain_elevation_mapping
)
ament_package()
