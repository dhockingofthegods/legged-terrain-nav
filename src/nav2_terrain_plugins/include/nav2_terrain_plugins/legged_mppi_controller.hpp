#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav2_core/controller.hpp>
#include <nav2_core/goal_checker.hpp>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <nav2_util/lifecycle_node.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include "nav2_terrain_plugins/legged_mppi_core.hpp"
#include "nav2_terrain_plugins/terrain_traversability_layer.hpp"

namespace nav2_terrain_plugins {

class LeggedMPPIController : public nav2_core::Controller {
 public:
  LeggedMPPIController() = default;
  ~LeggedMPPIController() override = default;

  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,
                 std::string name,
                 std::shared_ptr<tf2_ros::Buffer> tf,
                 std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void cleanup() override;
  void activate() override;
  void deactivate() override;

  void setPlan(const nav_msgs::msg::Path& path) override;
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
      const geometry_msgs::msg::PoseStamped& pose,
      const geometry_msgs::msg::Twist& velocity,
      nav2_core::GoalChecker* goal_checker) override;
  void setSpeedLimit(const double& speed_limit, const bool& percentage) override;

 private:
  struct TrackedCluster {
    double x{0.0};
    double y{0.0};
    double vx{0.0};
    double vy{0.0};
    double radius{0.25};
    rclcpp::Time last_seen{0, 0, RCL_ROS_TIME};
    int hits{1};
  };

  std::shared_ptr<TerrainTraversabilityLayer> findTerrainLayer() const;
  std::vector<DynamicObstacle2D> updateDynamicObstacles(
      const terrain_elevation_mapping::TerrainMap* map,
      const RobotState2D& state,
      const rclcpp::Time& stamp);
  void publishRollouts(const MPPISolveResult& res, const std::string& frame_id,
                       const rclcpp::Time& stamp);

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::string name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::unique_ptr<LeggedMPPICore> core_;
  std::vector<Pose2D> global_path_;
  double base_max_speed_mps_{0.70};
  unsigned int step_counter_{0};

  std::vector<TrackedCluster> tracked_clusters_;
  rclcpp::Time last_cluster_update_{0, 0, RCL_ROS_TIME};
  bool has_cluster_update_{false};

  rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>::SharedPtr rollout_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr safe_cmd_sub_;
  std::mutex safe_cmd_mutex_;
  ControlCmd last_safe_cmd_{};
  rclcpp::Time last_safe_cmd_time_{0, 0, RCL_ROS_TIME};
  bool has_safe_cmd_{false};
  rclcpp::Logger logger_{rclcpp::get_logger("LeggedMPPIController")};
};

}  // namespace nav2_terrain_plugins
