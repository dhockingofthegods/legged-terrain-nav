#pragma once

#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include <behaviortree_cpp_v3/action_node.h>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include "terrain_elevation_mapping/terrain_map.hpp"
#include "terrain_nav_msgs/msg/terrain_grid.hpp"

namespace nav2_terrain_plugins {

/// Shared helper to lazily attach ROS pub/sub onto blackboard node for legged recovery BT nodes.
class LeggedBtContext {
 public:
  void ensureInitialized(const BT::Blackboard::Ptr& blackboard);
  void publishCmdVel(double vx, double vy, double wz);
  bool isBackSafe(double distance_m, double min_traversability, double max_slope_rad) const;
  bool isFlatForYawScan(double max_slope_rad) const;

 private:
  mutable std::mutex mutex_;
  bool initialized_{false};
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<terrain_nav_msgs::msg::TerrainGrid>::SharedPtr grid_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  std::shared_ptr<terrain_elevation_mapping::TerrainMap> map_;
  double robot_x_{0.0};
  double robot_y_{0.0};
  double robot_yaw_{0.0};
  bool has_odom_{false};
};

class SlowStepBackOnFlat : public BT::StatefulActionNode {
 public:
  SlowStepBackOnFlat(const std::string& name, const BT::NodeConfiguration& config);

  static BT::PortsList providedPorts() {
    return {
        BT::InputPort<double>("backup_dist", 0.35, "Backward distance [m]"),
        BT::InputPort<double>("backup_speed", 0.12, "Backward speed [m/s]"),
        BT::InputPort<double>("min_traversability", 0.45, "Minimum rear traversability"),
    };
  }

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

 private:
  std::shared_ptr<LeggedBtContext> ctx_;
  std::chrono::steady_clock::time_point start_time_;
  double duration_sec_{2.5};
  double speed_{0.12};
  double min_trav_{0.45};
};

class SmallYawSway : public BT::StatefulActionNode {
 public:
  SmallYawSway(const std::string& name, const BT::NodeConfiguration& config);

  static BT::PortsList providedPorts() {
    return {
        BT::InputPort<double>("sway_angle_rad", 0.26, "Bounded scan angle (~15 deg)"),
        BT::InputPort<double>("yaw_rate", 0.30, "Scan yaw rate [rad/s]"),
    };
  }

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

 private:
  std::shared_ptr<LeggedBtContext> ctx_;
  std::chrono::steady_clock::time_point start_time_;
  double half_period_sec_{0.85};
  double yaw_rate_{0.30};
};

class SafeStopStance : public BT::SyncActionNode {
 public:
  SafeStopStance(const std::string& name, const BT::NodeConfiguration& config);

  static BT::PortsList providedPorts() { return {}; }
  BT::NodeStatus tick() override;

 private:
  std::shared_ptr<LeggedBtContext> ctx_;
};

}  // namespace nav2_terrain_plugins
