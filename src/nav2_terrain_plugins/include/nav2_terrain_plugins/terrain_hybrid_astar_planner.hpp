#pragma once

#include <memory>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_core/global_planner.hpp>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <nav2_util/lifecycle_node.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>

#include "nav2_terrain_plugins/terrain_hybrid_astar_core.hpp"
#include "nav2_terrain_plugins/terrain_traversability_layer.hpp"

namespace nav2_terrain_plugins {

class TerrainHybridAStarPlanner : public nav2_core::GlobalPlanner {
 public:
  TerrainHybridAStarPlanner() = default;
  ~TerrainHybridAStarPlanner() override = default;

  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,
                 std::string name,
                 std::shared_ptr<tf2_ros::Buffer> tf,
                 std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void cleanup() override;
  void activate() override;
  void deactivate() override;

  nav_msgs::msg::Path createPlan(const geometry_msgs::msg::PoseStamped& start,
                                 const geometry_msgs::msg::PoseStamped& goal) override;

 private:
  std::shared_ptr<TerrainTraversabilityLayer> findTerrainLayer() const;

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::string name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::string global_frame_{"odom"};
  std::unique_ptr<TerrainHybridAStarCore> core_;
  rclcpp::Logger logger_{rclcpp::get_logger("TerrainHybridAStarPlanner")};
};

}  // namespace nav2_terrain_plugins
