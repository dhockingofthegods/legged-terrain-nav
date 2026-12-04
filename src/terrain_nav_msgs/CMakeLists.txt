cmake_minimum_required(VERSION 3.16)
project(terrain_nav_msgs LANGUAGES C CXX)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TerrainGrid.msg"
  "msg/Footstep.msg"
  "msg/FootstepPlan.msg"
  "msg/TerrainHints.msg"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
