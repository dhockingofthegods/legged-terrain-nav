#include "nav2_terrain_plugins/legged_bt_nodes.hpp"

#include <algorithm>
#include <cmath>

#include <behaviortree_cpp_v3/bt_factory.h>

#include "terrain_elevation_mapping/grid_map_converter.hpp"

namespace nav2_terrain_plugins {

namespace {
double yawFromQuat(const geometry_msgs::msg::Quaternion& q) {
  const double siny = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny, cosy);
}
}  // namespace

void LeggedBtContext::ensureInitialized(const BT::Blackboard::Ptr& blackboard) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (initialized_) {
    return;
  }
  if (blackboard) {
    try {
      node_ = blackboard->get<rclcpp::Node::SharedPtr>("node");
    } catch (const std::exception&) {
      node_.reset();
    }
  }
  if (!node_ && rclcpp::ok()) {
    node_ = std::make_shared<rclcpp::Node>("legged_bt_recovery_helper");
  }
  if (!node_) {
    return;
  }

  cmd_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel_raw", 10);
  grid_sub_ = node_->create_subscription<terrain_nav_msgs::msg::TerrainGrid>(
      "/terrain/grid", rclcpp::SensorDataQoS(),
      [this](const terrain_nav_msgs::msg::TerrainGrid::SharedPtr msg) {
        auto parsed = terrain_elevation_mapping::fromTerrainGridMsg(*msg);
        if (parsed) {
          std::lock_guard<std::mutex> g(mutex_);
          map_ = std::move(parsed);
        }
      });
  odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      "/odometry/high_rate", rclcpp::SensorDataQoS(),
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        std::lock_guard<std::mutex> g(mutex_);
        robot_x_ = msg->pose.pose.position.x;
        robot_y_ = msg->pose.pose.position.y;
        robot_yaw_ = yawFromQuat(msg->pose.pose.orientation);
        has_odom_ = true;
      });
  initialized_ = true;
}

void LeggedBtContext::publishCmdVel(double vx, double vy, double wz) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!cmd_pub_) {
    return;
  }
  geometry_msgs::msg::Twist msg;
  msg.linear.x = vx;
  msg.linear.y = vy;
  msg.angular.z = wz;
  cmd_pub_->publish(msg);
}

bool LeggedBtContext::isBackSafe(double distance_m,
                                 double min_traversability,
                                 double max_slope_rad) const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!map_ || !has_odom_) {
    return false;
  }
  const int steps = 5;
  for (int i = 1; i <= steps; ++i) {
    const double d = distance_m * static_cast<double>(i) / static_cast<double>(steps);
    const double wx = robot_x_ - d * std::cos(robot_yaw_);
    const double wy = robot_y_ - d * std::sin(robot_yaw_);
    if (!map_->isInside(wx, wy)) {
      return false;
    }
    const float t = map_->sampleNearestWorld("traversability_base", wx, wy);
    const float sl = map_->sampleNearestWorld("slope", wx, wy);
    if (!std::isfinite(t) || !std::isfinite(sl)) {
      return false;
    }
    if (t < static_cast<float>(min_traversability) || sl > static_cast<float>(max_slope_rad)) {
      return false;
    }
  }
  return true;
}

bool LeggedBtContext::isFlatForYawScan(double max_slope_rad) const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!map_ || !has_odom_) {
    return true;
  }
  const float sl = map_->sampleNearestWorld("slope", robot_x_, robot_y_);
  if (!std::isfinite(sl)) {
    return true;
  }
  return sl <= static_cast<float>(max_slope_rad);
}

SlowStepBackOnFlat::SlowStepBackOnFlat(const std::string& name,
                                       const BT::NodeConfiguration& config)
    : BT::StatefulActionNode(name, config), ctx_(std::make_shared<LeggedBtContext>()) {}

BT::NodeStatus SlowStepBackOnFlat::onStart() {
  ctx_->ensureInitialized(config().blackboard);
  double dist = 0.35;
  getInput("backup_dist", dist);
  getInput("backup_speed", speed_);
  getInput("min_traversability", min_trav_);
  speed_ = std::clamp(speed_, 0.05, 0.20);
  duration_sec_ = std::clamp(dist / speed_, 0.5, 4.0);

  if (!ctx_->isBackSafe(dist + 0.15, min_trav_, 10.0 * M_PI / 180.0)) {
    ctx_->publishCmdVel(0.0, 0.0, 0.0);
    return BT::NodeStatus::FAILURE;
  }
  start_time_ = std::chrono::steady_clock::now();
  ctx_->publishCmdVel(-speed_, 0.0, 0.0);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus SlowStepBackOnFlat::onRunning() {
  if (!ctx_->isBackSafe(0.25, min_trav_, 12.0 * M_PI / 180.0)) {
    ctx_->publishCmdVel(0.0, 0.0, 0.0);
    return BT::NodeStatus::FAILURE;
  }
  const double elapsed =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time_).count();
  if (elapsed >= duration_sec_) {
    ctx_->publishCmdVel(0.0, 0.0, 0.0);
    return BT::NodeStatus::SUCCESS;
  }
  ctx_->publishCmdVel(-speed_, 0.0, 0.0);
  return BT::NodeStatus::RUNNING;
}

void SlowStepBackOnFlat::onHalted() {
  ctx_->publishCmdVel(0.0, 0.0, 0.0);
}

SmallYawSway::SmallYawSway(const std::string& name, const BT::NodeConfiguration& config)
    : BT::StatefulActionNode(name, config), ctx_(std::make_shared<LeggedBtContext>()) {}

BT::NodeStatus SmallYawSway::onStart() {
  ctx_->ensureInitialized(config().blackboard);
  if (!ctx_->isFlatForYawScan(12.0 * M_PI / 180.0)) {
    ctx_->publishCmdVel(0.0, 0.0, 0.0);
    return BT::NodeStatus::FAILURE;
  }
  double angle = 0.26;
  getInput("sway_angle_rad", angle);
  getInput("yaw_rate", yaw_rate_);
  yaw_rate_ = std::clamp(yaw_rate_, 0.1, 0.5);
  half_period_sec_ = std::clamp(angle / yaw_rate_, 0.3, 2.0);
  start_time_ = std::chrono::steady_clock::now();
  ctx_->publishCmdVel(0.0, 0.0, yaw_rate_);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus SmallYawSway::onRunning() {
  const double elapsed =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time_).count();
  if (elapsed < half_period_sec_) {
    ctx_->publishCmdVel(0.0, 0.0, yaw_rate_);
    return BT::NodeStatus::RUNNING;
  }
  if (elapsed < 3.0 * half_period_sec_) {
    ctx_->publishCmdVel(0.0, 0.0, -yaw_rate_);
    return BT::NodeStatus::RUNNING;
  }
  if (elapsed < 4.0 * half_period_sec_) {
    ctx_->publishCmdVel(0.0, 0.0, yaw_rate_);
    return BT::NodeStatus::RUNNING;
  }
  ctx_->publishCmdVel(0.0, 0.0, 0.0);
  return BT::NodeStatus::SUCCESS;
}

void SmallYawSway::onHalted() {
  ctx_->publishCmdVel(0.0, 0.0, 0.0);
}

SafeStopStance::SafeStopStance(const std::string& name, const BT::NodeConfiguration& config)
    : BT::SyncActionNode(name, config), ctx_(std::make_shared<LeggedBtContext>()) {}

BT::NodeStatus SafeStopStance::tick() {
  ctx_->ensureInitialized(config().blackboard);
  ctx_->publishCmdVel(0.0, 0.0, 0.0);
  return BT::NodeStatus::SUCCESS;
}

}  // namespace nav2_terrain_plugins

BT_REGISTER_NODES(factory) {
  factory.registerNodeType<nav2_terrain_plugins::SlowStepBackOnFlat>("SlowStepBackOnFlat");
  factory.registerNodeType<nav2_terrain_plugins::SmallYawSway>("SmallYawSway");
  factory.registerNodeType<nav2_terrain_plugins::SafeStopStance>("SafeStopStance");
}
