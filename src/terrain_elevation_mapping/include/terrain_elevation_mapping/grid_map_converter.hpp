#pragma once

#include <memory>
#include <string>
#include <vector>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/time.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "terrain_elevation_mapping/terrain_map.hpp"
#include "terrain_nav_msgs/msg/terrain_grid.hpp"

#ifdef HAVE_GRID_MAP
#include <grid_map_msgs/msg/grid_map.hpp>
#endif

namespace terrain_elevation_mapping {

terrain_nav_msgs::msg::TerrainGrid toTerrainGridMsg(
    const TerrainMap& map,
    const std::string& frame_id,
    const rclcpp::Time& stamp,
    const std::vector<std::string>& export_layers = {
        "elevation", "variance", "normal_x", "normal_y", "normal_z",
        "slope", "roughness", "step_height", "cliff_margin",
        "traversability_base", "foothold_score"});

std::shared_ptr<TerrainMap> fromTerrainGridMsg(const terrain_nav_msgs::msg::TerrainGrid& msg);

nav_msgs::msg::OccupancyGrid toOccupancyGridMsg(const TerrainMap& map,
                                                const std::string& frame_id,
                                                const rclcpp::Time& stamp,
                                                double cost_gamma = 1.5);

sensor_msgs::msg::PointCloud2 toColoredPointCloudMsg(const TerrainMap& map,
                                                     const std::string& frame_id,
                                                     const rclcpp::Time& stamp);

#ifdef HAVE_GRID_MAP
grid_map_msgs::msg::GridMap toGridMapMsg(const TerrainMap& map,
                                          const std::string& frame_id,
                                          const rclcpp::Time& stamp);
#endif

}  // namespace terrain_elevation_mapping
