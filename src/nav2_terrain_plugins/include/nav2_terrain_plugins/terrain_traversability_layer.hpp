#pragma once

#include <Eigen/Core>
#include <memory>
#include <mutex>
#include <string>

#include <nav2_costmap_2d/layer.hpp>
#include <nav2_costmap_2d/layered_costmap.hpp>
#include <rclcpp/rclcpp.hpp>

#include "terrain_elevation_mapping/terrain_map.hpp"
#include "terrain_nav_msgs/msg/terrain_grid.hpp"

namespace nav2_terrain_plugins {

struct TerrainSample {
  bool valid{false};
  float elevation{0.0F};
  float variance{0.01F};
  float traversability{1.0F};
  float foothold{1.0F};
  float cliff_margin{0.0F};
  Eigen::Vector3f normal{Eigen::Vector3f(0.0F, 0.0F, 1.0F)};
};

class TerrainTraversabilityLayer : public nav2_costmap_2d::Layer {
 public:
  TerrainTraversabilityLayer() = default;
  ~TerrainTraversabilityLayer() override = default;

  void onInitialize() override;
  void updateBounds(double robot_x, double robot_y, double robot_yaw,
                    double* min_x, double* min_y, double* max_x, double* max_y) override;
  void updateCosts(nav2_costmap_2d::Costmap2D& master_grid,
                   int min_i, int min_j, int max_i, int max_j) override;
  void reset() override;
  bool isClearable() override { return false; }

  /// Thread-safe zero-copy access to the latest TerrainMap for in-process planners/controllers.
  std::shared_ptr<const terrain_elevation_mapping::TerrainMap> getTerrainMap() const;

  bool queryTerrain(double world_x, double world_y, TerrainSample& out) const;

 private:
  void onTerrainGrid(const terrain_nav_msgs::msg::TerrainGrid::SharedPtr& msg);

  std::string terrain_topic_{"/terrain/grid"};
  double cost_gamma_{1.5};
  bool unknown_as_lethal_{false};
  double lethal_traversability_thresh_{0.02};

  mutable std::mutex map_mutex_;
  std::shared_ptr<terrain_elevation_mapping::TerrainMap> terrain_map_;
  rclcpp::Subscription<terrain_nav_msgs::msg::TerrainGrid>::SharedPtr terrain_sub_;
  double last_bounds_min_x_{0.0};
  double last_bounds_min_y_{0.0};
  double last_bounds_max_x_{0.0};
  double last_bounds_max_y_{0.0};
  bool has_map_{false};
};

}  // namespace nav2_terrain_plugins
