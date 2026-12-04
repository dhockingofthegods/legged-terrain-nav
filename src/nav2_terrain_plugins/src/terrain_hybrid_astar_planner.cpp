#include "nav2_terrain_plugins/terrain_hybrid_astar_planner.hpp"

#include <chrono>
#include <cmath>

#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_util/node_utils.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace nav2_terrain_plugins {

void TerrainHybridAStarPlanner::configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) {
  node_ = parent;
  name_ = std::move(name);
  tf_ = std::move(tf);
  costmap_ros_ = std::move(costmap_ros);

  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("TerrainHybridAStarPlanner: failed to lock lifecycle node");
  }
  logger_ = node->get_logger();
  if (costmap_ros_) {
    global_frame_ = costmap_ros_->getGlobalFrameID();
  }

  HybridAStarConfig cfg;
  nav2_util::declare_parameter_if_not_declared(
      node, name_ + ".planner_resolution_m", rclcpp::ParameterValue(0.15));
  nav2_util::declare_parameter_if_not_declared(
      node, name_ + ".weight_traversability", rclcpp::ParameterValue(2.0));
  nav2_util::declare_parameter_if_not_declared(
      node, name_ + ".weight_pitch", rclcpp::ParameterValue(3.0));
  nav2_util::declare_parameter_if_not_declared(
      node, name_ + ".weight_roll", rclcpp::ParameterValue(12.0));
  nav2_util::declare_parameter_if_not_declared(
      node, name_ + ".weight_sidestep", rclcpp::ParameterValue(1.8));
  nav2_util::declare_parameter_if_not_declared(
      node, name_ + ".weight_reverse", rclcpp::ParameterValue(2.5));
  nav2_util::declare_parameter_if_not_declared(
      node, name_ + ".max_roll_deg", rclcpp::ParameterValue(18.0));
  nav2_util::declare_parameter_if_not_declared(
      node, name_ + ".max_expansions", rclcpp::ParameterValue(25000));

  node->get_parameter(name_ + ".planner_resolution_m", cfg.planner_resolution_m);
  node->get_parameter(name_ + ".weight_traversability", cfg.weight_traversability);
  node->get_parameter(name_ + ".weight_pitch", cfg.weight_pitch);
  node->get_parameter(name_ + ".weight_roll", cfg.weight_roll);
  node->get_parameter(name_ + ".weight_sidestep", cfg.weight_sidestep);
  node->get_parameter(name_ + ".weight_reverse", cfg.weight_reverse);
  double max_roll_deg = 18.0;
  node->get_parameter(name_ + ".max_roll_deg", max_roll_deg);
  cfg.max_roll_rad = max_roll_deg * M_PI / 180.0;
  node->get_parameter(name_ + ".max_expansions", cfg.max_expansions);

  core_ = std::make_unique<TerrainHybridAStarCore>(cfg);
  RCLCPP_INFO(logger_, "TerrainHybridAStarPlanner configured (w_roll=%.1f, w_pitch=%.1f)",
              cfg.weight_roll, cfg.weight_pitch);
}

void TerrainHybridAStarPlanner::cleanup() {
  core_.reset();
}

void TerrainHybridAStarPlanner::activate() {
  RCLCPP_INFO(logger_, "TerrainHybridAStarPlanner activated");
}

void TerrainHybridAStarPlanner::deactivate() {
  RCLCPP_INFO(logger_, "TerrainHybridAStarPlanner deactivated");
}

std::shared_ptr<TerrainTraversabilityLayer> TerrainHybridAStarPlanner::findTerrainLayer() const {
  if (!costmap_ros_ || !costmap_ros_->getLayeredCostmap()) {
    return nullptr;
  }
  auto* plugins = costmap_ros_->getLayeredCostmap()->getPlugins();
  if (!plugins) {
    return nullptr;
  }
  for (const auto& layer : *plugins) {
    auto typed = std::dynamic_pointer_cast<TerrainTraversabilityLayer>(layer);
    if (typed) {
      return typed;
    }
  }
  return nullptr;
}

nav_msgs::msg::Path TerrainHybridAStarPlanner::createPlan(
    const geometry_msgs::msg::PoseStamped& start,
    const geometry_msgs::msg::PoseStamped& goal) {
  nav_msgs::msg::Path path;
  path.header.frame_id = global_frame_;
  if (auto node = node_.lock()) {
    path.header.stamp = node->now();
  } else {
    path.header.stamp = start.header.stamp;
  }

  if (!core_) {
    return path;
  }

  const Pose2D s_pose{start.pose.position.x, start.pose.position.y,
                      tf2::getYaw(start.pose.orientation)};
  const Pose2D g_pose{goal.pose.position.x, goal.pose.position.y,
                      tf2::getYaw(goal.pose.orientation)};

  std::shared_ptr<const terrain_elevation_mapping::TerrainMap> terrain_map;
  if (auto layer = findTerrainLayer()) {
    terrain_map = layer->getTerrainMap();
  }

  TerrainHybridAStarCore::ExtraCostFn extra_cost_fn = nullptr;
  nav2_costmap_2d::Costmap2D* costmap =
      costmap_ros_ ? costmap_ros_->getCostmap() : nullptr;
  if (costmap) {
    extra_cost_fn = [costmap](double wx, double wy) -> unsigned char {
      unsigned int mx = 0, my = 0;
      if (!costmap->worldToMap(wx, wy, mx, my)) {
        return nav2_costmap_2d::FREE_SPACE;
      }
      return costmap->getCost(mx, my);
    };
  }

  const auto t0 = std::chrono::steady_clock::now();
  const auto res = core_->plan(terrain_map.get(), s_pose, g_pose, extra_cost_fn);
  const auto t1 = std::chrono::steady_clock::now();
  const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

  if (!res.success) {
    RCLCPP_WARN(logger_, "TerrainHybridAStarPlanner failed to find path in %.1f ms (%d expansions)",
                ms, res.expansions);
    return path;
  }

  path.poses.reserve(res.path.size());
  for (const auto& p : res.path) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = path.header;
    ps.pose.position.x = p.x;
    ps.pose.position.y = p.y;
    ps.pose.position.z = terrain_map && terrain_map->isInside(p.x, p.y)
                              ? terrain_map->sampleNearestWorld("elevation", p.x, p.y)
                              : 0.0;
    if (!std::isfinite(ps.pose.position.z)) {
      ps.pose.position.z = 0.0;
    }
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, p.yaw);
    ps.pose.orientation = tf2::toMsg(q);
    path.poses.push_back(ps);
  }

  RCLCPP_DEBUG(logger_, "TerrainHybridAStarPlanner solved %zu poses in %.2f ms (%d expansions)",
               path.poses.size(), ms, res.expansions);
  return path;
}

}  // namespace nav2_terrain_plugins

PLUGINLIB_EXPORT_CLASS(nav2_terrain_plugins::TerrainHybridAStarPlanner, nav2_core::GlobalPlanner)
