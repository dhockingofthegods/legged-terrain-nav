#include "nav2_terrain_plugins/terrain_traversability_layer.hpp"

#include <algorithm>
#include <cmath>

#include <nav2_costmap_2d/cost_values.hpp>
#include <pluginlib/class_list_macros.hpp>

#include "terrain_elevation_mapping/grid_map_converter.hpp"

namespace nav2_terrain_plugins {

void TerrainTraversabilityLayer::onInitialize() {
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("TerrainTraversabilityLayer: failed to lock lifecycle node");
  }

  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("terrain_topic", rclcpp::ParameterValue(std::string("/terrain/grid")));
  declareParameter("cost_gamma", rclcpp::ParameterValue(1.5));
  declareParameter("unknown_as_lethal", rclcpp::ParameterValue(false));
  declareParameter("lethal_traversability_thresh", rclcpp::ParameterValue(0.02));

  node->get_parameter(name_ + ".enabled", enabled_);
  node->get_parameter(name_ + ".terrain_topic", terrain_topic_);
  node->get_parameter(name_ + ".cost_gamma", cost_gamma_);
  node->get_parameter(name_ + ".unknown_as_lethal", unknown_as_lethal_);
  node->get_parameter(name_ + ".lethal_traversability_thresh", lethal_traversability_thresh_);

  terrain_sub_ = node->create_subscription<terrain_nav_msgs::msg::TerrainGrid>(
      terrain_topic_, rclcpp::SensorDataQoS(),
      [this](const terrain_nav_msgs::msg::TerrainGrid::SharedPtr msg) { onTerrainGrid(msg); });

  current_ = true;
  RCLCPP_INFO(logger_, "TerrainTraversabilityLayer initialized (topic=%s, gamma=%.2f)",
              terrain_topic_.c_str(), cost_gamma_);
}

void TerrainTraversabilityLayer::onTerrainGrid(
    const terrain_nav_msgs::msg::TerrainGrid::SharedPtr& msg) {
  auto map = terrain_elevation_mapping::fromTerrainGridMsg(*msg);
  if (!map) {
    return;
  }
  std::lock_guard<std::mutex> lock(map_mutex_);
  terrain_map_ = std::move(map);
  has_map_ = true;
  current_ = true;
}

void TerrainTraversabilityLayer::reset() {
  std::lock_guard<std::mutex> lock(map_mutex_);
  terrain_map_.reset();
  has_map_ = false;
  current_ = false;
}

std::shared_ptr<const terrain_elevation_mapping::TerrainMap>
TerrainTraversabilityLayer::getTerrainMap() const {
  std::lock_guard<std::mutex> lock(map_mutex_);
  return terrain_map_;
}

bool TerrainTraversabilityLayer::queryTerrain(double world_x, double world_y,
                                              TerrainSample& out) const {
  auto map = getTerrainMap();
  if (!map || !map->isInside(world_x, world_y)) {
    out.valid = false;
    return false;
  }

  const float elev = map->sampleNearestWorld("elevation", world_x, world_y);
  const float trav = map->sampleNearestWorld("traversability_base", world_x, world_y);
  if (!std::isfinite(elev) || !std::isfinite(trav)) {
    out.valid = false;
    return false;
  }

  out.valid = true;
  out.elevation = elev;
  out.traversability = std::clamp(trav, 0.0F, 1.0F);
  out.variance = map->hasLayer("variance")
                     ? map->sampleNearestWorld("variance", world_x, world_y)
                     : 0.01F;
  if (!std::isfinite(out.variance)) {
    out.variance = 0.01F;
  }
  out.foothold = map->hasLayer("foothold_score")
                     ? map->sampleNearestWorld("foothold_score", world_x, world_y)
                     : out.traversability;
  if (!std::isfinite(out.foothold)) {
    out.foothold = out.traversability;
  }
  out.cliff_margin = map->hasLayer("cliff_margin")
                         ? map->sampleNearestWorld("cliff_margin", world_x, world_y)
                         : 0.0F;
  if (!std::isfinite(out.cliff_margin)) {
    out.cliff_margin = 0.0F;
  }

  float nx = map->hasLayer("normal_x") ? map->sampleNearestWorld("normal_x", world_x, world_y) : 0.0F;
  float ny = map->hasLayer("normal_y") ? map->sampleNearestWorld("normal_y", world_x, world_y) : 0.0F;
  float nz = map->hasLayer("normal_z") ? map->sampleNearestWorld("normal_z", world_x, world_y) : 1.0F;
  if (!std::isfinite(nx) || !std::isfinite(ny) || !std::isfinite(nz)) {
    out.normal = Eigen::Vector3f(0.0F, 0.0F, 1.0F);
  } else {
    out.normal = Eigen::Vector3f(nx, ny, nz).normalized();
  }
  return true;
}

void TerrainTraversabilityLayer::updateBounds(double /*robot_x*/,
                                              double /*robot_y*/,
                                              double /*robot_yaw*/,
                                              double* min_x,
                                              double* min_y,
                                              double* max_x,
                                              double* max_y) {
  if (!enabled_) {
    return;
  }
  auto map = getTerrainMap();
  if (!map) {
    return;
  }
  last_bounds_min_x_ = map->centerX() - 0.5 * map->lengthX();
  last_bounds_max_x_ = map->centerX() + 0.5 * map->lengthX();
  last_bounds_min_y_ = map->centerY() - 0.5 * map->lengthY();
  last_bounds_max_y_ = map->centerY() + 0.5 * map->lengthY();

  *min_x = std::min(*min_x, last_bounds_min_x_);
  *min_y = std::min(*min_y, last_bounds_min_y_);
  *max_x = std::max(*max_x, last_bounds_max_x_);
  *max_y = std::max(*max_y, last_bounds_max_y_);
}

void TerrainTraversabilityLayer::updateCosts(nav2_costmap_2d::Costmap2D& master_grid,
                                             int min_i, int min_j, int max_i, int max_j) {
  if (!enabled_) {
    return;
  }
  auto map = getTerrainMap();
  if (!map || !map->hasLayer("traversability_base")) {
    return;
  }

  const std::size_t idx_trav = map->layerIndex("traversability_base");
  for (int j = min_j; j < max_j; ++j) {
    for (int i = min_i; i < max_i; ++i) {
      double wx = 0.0, wy = 0.0;
      master_grid.mapToWorld(static_cast<unsigned int>(i), static_cast<unsigned int>(j), wx, wy);
      int gx = 0, gy = 0;
      if (!map->worldToGrid(wx, wy, gx, gy)) {
        continue;
      }
      const float t = map->at(idx_trav, gx, gy);
      unsigned char cost = nav2_costmap_2d::NO_INFORMATION;
      if (!std::isfinite(t)) {
        cost = unknown_as_lethal_ ? nav2_costmap_2d::LETHAL_OBSTACLE
                                  : nav2_costmap_2d::NO_INFORMATION;
      } else if (t <= static_cast<float>(lethal_traversability_thresh_)) {
        cost = nav2_costmap_2d::LETHAL_OBSTACLE;
      } else {
        const double c =
            252.0 * std::pow(1.0 - std::clamp(static_cast<double>(t), 0.0, 1.0), cost_gamma_);
        cost = static_cast<unsigned char>(std::clamp(std::llround(c), 0LL, 252LL));
      }
      master_grid.setCost(static_cast<unsigned int>(i), static_cast<unsigned int>(j), cost);
    }
  }
}

}  // namespace nav2_terrain_plugins

PLUGINLIB_EXPORT_CLASS(nav2_terrain_plugins::TerrainTraversabilityLayer, nav2_costmap_2d::Layer)
