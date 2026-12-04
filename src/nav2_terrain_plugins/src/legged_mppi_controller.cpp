#include "nav2_terrain_plugins/legged_mppi_controller.hpp"

#include <chrono>
#include <cmath>

#include <nav2_util/node_utils.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace nav2_terrain_plugins {

void LeggedMPPIController::configure(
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
    throw std::runtime_error("LeggedMPPIController: failed to lock lifecycle node");
  }
  logger_ = node->get_logger();

  LeggedMPPIConfig cfg;
  nav2_util::declare_parameter_if_not_declared(node, name_ + ".num_samples",
                                               rclcpp::ParameterValue(512));
  nav2_util::declare_parameter_if_not_declared(node, name_ + ".horizon_steps",
                                               rclcpp::ParameterValue(20));
  nav2_util::declare_parameter_if_not_declared(node, name_ + ".dt_sec",
                                               rclcpp::ParameterValue(0.1));
  nav2_util::declare_parameter_if_not_declared(node, name_ + ".vx_max_fwd",
                                               rclcpp::ParameterValue(0.70));
  nav2_util::declare_parameter_if_not_declared(node, name_ + ".vx_max_rev",
                                               rclcpp::ParameterValue(0.25));
  nav2_util::declare_parameter_if_not_declared(node, name_ + ".vy_max",
                                               rclcpp::ParameterValue(0.25));
  nav2_util::declare_parameter_if_not_declared(node, name_ + ".wz_max",
                                               rclcpp::ParameterValue(0.90));
  nav2_util::declare_parameter_if_not_declared(node, name_ + ".nominal_speed_mps",
                                               rclcpp::ParameterValue(0.45));
  nav2_util::declare_parameter_if_not_declared(node, name_ + ".max_roll_deg",
                                               rclcpp::ParameterValue(16.0));
  nav2_util::declare_parameter_if_not_declared(node, name_ + ".weight_slope_roll",
                                               rclcpp::ParameterValue(80.0));
  nav2_util::declare_parameter_if_not_declared(node, name_ + ".weight_jerk",
                                               rclcpp::ParameterValue(3.5));
  nav2_util::declare_parameter_if_not_declared(node, name_ + ".lookahead_dist_m",
                                               rclcpp::ParameterValue(0.65));
  nav2_util::declare_parameter_if_not_declared(node, name_ + ".weight_goal",
                                               rclcpp::ParameterValue(24.0));
  nav2_util::declare_parameter_if_not_declared(node, name_ + ".weight_traversability",
                                               rclcpp::ParameterValue(45.0));
  nav2_util::declare_parameter_if_not_declared(node, name_ + ".weight_speed_mod",
                                               rclcpp::ParameterValue(14.0));
  nav2_util::declare_parameter_if_not_declared(node, name_ + ".min_terrain_speed_scale",
                                               rclcpp::ParameterValue(0.25));
  nav2_util::declare_parameter_if_not_declared(node, name_ + ".robot_half_width_m",
                                               rclcpp::ParameterValue(0.16));

  node->get_parameter(name_ + ".num_samples", cfg.num_samples);
  node->get_parameter(name_ + ".horizon_steps", cfg.horizon_steps);
  node->get_parameter(name_ + ".dt_sec", cfg.dt_sec);
  node->get_parameter(name_ + ".vx_max_fwd", cfg.vx_max_fwd);
  node->get_parameter(name_ + ".vx_max_rev", cfg.vx_max_rev);
  node->get_parameter(name_ + ".vy_max", cfg.vy_max);
  node->get_parameter(name_ + ".wz_max", cfg.wz_max);
  node->get_parameter(name_ + ".nominal_speed_mps", cfg.nominal_speed_mps);
  double max_roll_deg = 16.0;
  node->get_parameter(name_ + ".max_roll_deg", max_roll_deg);
  cfg.max_roll_rad = max_roll_deg * M_PI / 180.0;
  node->get_parameter(name_ + ".weight_slope_roll", cfg.weight_slope_roll);
  node->get_parameter(name_ + ".weight_jerk", cfg.weight_jerk);
  node->get_parameter(name_ + ".lookahead_dist_m", cfg.lookahead_dist_m);
  node->get_parameter(name_ + ".weight_goal", cfg.weight_goal);
  node->get_parameter(name_ + ".weight_traversability", cfg.weight_traversability);
  node->get_parameter(name_ + ".weight_speed_mod", cfg.weight_speed_mod);
  node->get_parameter(name_ + ".min_terrain_speed_scale", cfg.min_terrain_speed_scale);
  node->get_parameter(name_ + ".robot_half_width_m", cfg.robot_half_width_m);

  base_max_speed_mps_ = cfg.vx_max_fwd;
  core_ = std::make_unique<LeggedMPPICore>(cfg);
  rollout_pub_ =
      node->create_publisher<visualization_msgs::msg::MarkerArray>("/navigation/mppi_rollouts", 5);
  safe_cmd_sub_ = node->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel_safe", 10,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(safe_cmd_mutex_);
        last_safe_cmd_.vx = msg->linear.x;
        last_safe_cmd_.vy = msg->linear.y;
        last_safe_cmd_.wz = msg->angular.z;
        if (auto n = node_.lock()) {
          last_safe_cmd_time_ = n->now();
        }
        has_safe_cmd_ = true;
      });

  RCLCPP_INFO(logger_, "LeggedMPPIController configured (K=%d, H=%d, vx=[%.2f, %.2f])",
              cfg.num_samples, cfg.horizon_steps, -cfg.vx_max_rev, cfg.vx_max_fwd);
}

void LeggedMPPIController::cleanup() {
  safe_cmd_sub_.reset();
  rollout_pub_.reset();
  core_.reset();
  global_path_.clear();
  tracked_clusters_.clear();
  has_cluster_update_ = false;
}

void LeggedMPPIController::activate() {
  if (rollout_pub_) {
    rollout_pub_->on_activate();
  }
}

void LeggedMPPIController::deactivate() {
  if (rollout_pub_) {
    rollout_pub_->on_deactivate();
  }
}

void LeggedMPPIController::setPlan(const nav_msgs::msg::Path& path) {
  global_path_.clear();
  global_path_.reserve(path.poses.size());
  for (const auto& ps : path.poses) {
    global_path_.push_back(
        Pose2D{ps.pose.position.x, ps.pose.position.y, tf2::getYaw(ps.pose.orientation)});
  }
}

void LeggedMPPIController::setSpeedLimit(const double& speed_limit, const bool& percentage) {
  if (!core_) {
    return;
  }
  if (percentage) {
    if (speed_limit <= 0.0 || speed_limit >= 100.0) {
      core_->setSpeedLimit(-1.0);
    } else {
      core_->setSpeedLimit(base_max_speed_mps_ * (speed_limit / 100.0));
    }
  } else {
    if (speed_limit <= 0.0) {
      core_->setSpeedLimit(-1.0);
    } else {
      core_->setSpeedLimit(speed_limit);
    }
  }
}

std::shared_ptr<TerrainTraversabilityLayer> LeggedMPPIController::findTerrainLayer() const {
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

std::vector<DynamicObstacle2D> LeggedMPPIController::updateDynamicObstacles(
    const terrain_elevation_mapping::TerrainMap* map,
    const RobotState2D& state,
    const rclcpp::Time& stamp) {
  std::vector<DynamicObstacle2D> out;
  if (!map || !map->hasLayer("elevation") || !map->hasLayer("traversability_base")) {
    return out;
  }

  const double dt_upd = has_cluster_update_ ? (stamp - last_cluster_update_).seconds() : 0.1;
  if (has_cluster_update_ && dt_upd < 0.08) {
    for (const auto& tc : tracked_clusters_) {
      const double spd = std::hypot(tc.vx, tc.vy);
      if (tc.hits >= 2 && spd >= 0.06 && spd <= 1.5) {
        out.push_back(DynamicObstacle2D{tc.x, tc.y, tc.vx, tc.vy, tc.radius});
      }
    }
    return out;
  }

  float floor_z = map->sampleNearestWorld("elevation", state.x, state.y);
  if (!std::isfinite(floor_z)) {
    floor_z = 0.0F;
  }

  const std::size_t idx_elev = map->layerIndex("elevation");
  const std::size_t idx_trav = map->layerIndex("traversability_base");
  const double scan_r = 3.5;

  struct RawCluster {
    double sum_x{0.0};
    double sum_y{0.0};
    double min_x{1.0e9};
    double max_x{-1.0e9};
    double min_y{1.0e9};
    double max_y{-1.0e9};
    int count{0};
  };
  std::vector<RawCluster> raw_clusters;

  for (int gy = 0; gy < map->sizeY(); gy += 2) {
    for (int gx = 0; gx < map->sizeX(); gx += 2) {
      const float elev = map->at(idx_elev, gx, gy);
      const float trav = map->at(idx_trav, gx, gy);
      if (!std::isfinite(elev) || !std::isfinite(trav)) {
        continue;
      }
      if (trav > 0.03F || (elev - floor_z) <= 0.22F) {
        continue;
      }
      double wx = 0.0, wy = 0.0;
      map->gridToWorld(gx, gy, wx, wy);
      if (std::hypot(wx - state.x, wy - state.y) > scan_r) {
        continue;
      }

      bool merged = false;
      for (auto& rc : raw_clusters) {
        const double cx = rc.sum_x / rc.count;
        const double cy = rc.sum_y / rc.count;
        if (std::hypot(wx - cx, wy - cy) <= 0.45) {
          rc.sum_x += wx;
          rc.sum_y += wy;
          rc.min_x = std::min(rc.min_x, wx);
          rc.max_x = std::max(rc.max_x, wx);
          rc.min_y = std::min(rc.min_y, wy);
          rc.max_y = std::max(rc.max_y, wy);
          ++rc.count;
          merged = true;
          break;
        }
      }
      if (!merged && raw_clusters.size() < 24) {
        raw_clusters.push_back(RawCluster{wx, wy, wx, wx, wy, wy, 1});
      }
    }
  }

  std::vector<TrackedCluster> next_tracks;
  for (const auto& rc : raw_clusters) {
    if (rc.count < 2) {
      continue;
    }
    const double span = std::hypot(rc.max_x - rc.min_x, rc.max_y - rc.min_y);
    if (span > 1.2) {
      continue;  // Ignore large static walls
    }
    const double cx = rc.sum_x / rc.count;
    const double cy = rc.sum_y / rc.count;
    const double rad = std::clamp(0.5 * span + 0.10, 0.24, 0.48);

    int best_idx = -1;
    double best_d = 0.40;
    for (std::size_t i = 0; i < tracked_clusters_.size(); ++i) {
      const double d = std::hypot(cx - tracked_clusters_[i].x, cy - tracked_clusters_[i].y);
      if (d < best_d) {
        best_d = d;
        best_idx = static_cast<int>(i);
      }
    }

    TrackedCluster tc;
    tc.x = cx;
    tc.y = cy;
    tc.radius = rad;
    tc.last_seen = stamp;
    if (best_idx >= 0 && dt_upd > 0.02) {
      const auto& prev = tracked_clusters_[static_cast<std::size_t>(best_idx)];
      const double inst_vx = (cx - prev.x) / dt_upd;
      const double inst_vy = (cy - prev.y) / dt_upd;
      tc.vx = 0.55 * prev.vx + 0.45 * inst_vx;
      tc.vy = 0.55 * prev.vy + 0.45 * inst_vy;
      tc.hits = prev.hits + 1;
    }
    next_tracks.push_back(tc);

    const double spd = std::hypot(tc.vx, tc.vy);
    if (tc.hits >= 2 && spd >= 0.06 && spd <= 1.5) {
      out.push_back(DynamicObstacle2D{tc.x, tc.y, tc.vx, tc.vy, tc.radius});
    }
  }

  // Keep recently lost tracks briefly (< 0.6 s) to handle momentary occlusion
  for (const auto& prev : tracked_clusters_) {
    if ((stamp - prev.last_seen).seconds() > 0.6) {
      continue;
    }
    bool matched = false;
    for (const auto& nt : next_tracks) {
      if (std::hypot(nt.x - prev.x, nt.y - prev.y) < 0.35) {
        matched = true;
        break;
      }
    }
    if (!matched) {
      next_tracks.push_back(prev);
    }
  }

  tracked_clusters_ = std::move(next_tracks);
  last_cluster_update_ = stamp;
  has_cluster_update_ = true;
  return out;
}

geometry_msgs::msg::TwistStamped LeggedMPPIController::computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped& pose,
    const geometry_msgs::msg::Twist& velocity,
    nav2_core::GoalChecker* /*goal_checker*/) {
  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.frame_id = pose.header.frame_id;
  if (auto node = node_.lock()) {
    cmd.header.stamp = node->now();
  } else {
    cmd.header.stamp = pose.header.stamp;
  }

  if (!core_) {
    return cmd;
  }

  std::shared_ptr<const terrain_elevation_mapping::TerrainMap> terrain_map;
  if (auto layer = findTerrainLayer()) {
    terrain_map = layer->getTerrainMap();
  }

  RobotState2D state;
  state.x = pose.pose.position.x;
  state.y = pose.pose.position.y;
  state.yaw = tf2::getYaw(pose.pose.orientation);
  state.vx = velocity.linear.x;
  state.vy = velocity.linear.y;
  state.wz = velocity.angular.z;

  const rclcpp::Time stamp_now(cmd.header.stamp, last_safe_cmd_time_.get_clock_type());
  {
    std::lock_guard<std::mutex> lock(safe_cmd_mutex_);
    if (has_safe_cmd_) {
      const double age_sec = (stamp_now - last_safe_cmd_time_).seconds();
      if (age_sec >= 0.0 && age_sec <= 0.25) {
        core_->syncExecutedCommand(last_safe_cmd_);
      }
    }
  }

  const auto dyn_obs = updateDynamicObstacles(terrain_map.get(), state, stamp_now);

  const auto t0 = std::chrono::steady_clock::now();
  const auto res = core_->computeControl(
      terrain_map.get(), global_path_, state, 42U + step_counter_++, dyn_obs);
  const auto t1 = std::chrono::steady_clock::now();
  const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

  cmd.twist.linear.x = res.command.vx;
  cmd.twist.linear.y = res.command.vy;
  cmd.twist.angular.z = res.command.wz;

  publishRollouts(res, pose.header.frame_id, cmd.header.stamp);
  RCLCPP_DEBUG(logger_, "LeggedMPPI solved in %.2f ms (vx=%.2f, vy=%.2f, wz=%.2f)", ms,
               res.command.vx, res.command.vy, res.command.wz);
  return cmd;
}

void LeggedMPPIController::publishRollouts(const MPPISolveResult& res,
                                           const std::string& frame_id,
                                           const rclcpp::Time& stamp) {
  if (!rollout_pub_ || !rollout_pub_->is_activated() ||
      rollout_pub_->get_subscription_count() == 0) {
    return;
  }

  visualization_msgs::msg::MarkerArray arr;
  int id = 0;
  for (const auto& traj : res.sample_trajectories) {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = frame_id;
    m.header.stamp = stamp;
    m.ns = "mppi_samples";
    m.id = id++;
    m.type = visualization_msgs::msg::Marker::LINE_STRIP;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.scale.x = 0.015;
    m.color.r = 0.3F;
    m.color.g = 0.7F;
    m.color.b = 1.0F;
    m.color.a = 0.35F;
    for (const auto& p : traj) {
      geometry_msgs::msg::Point pt;
      pt.x = p.x;
      pt.y = p.y;
      pt.z = 0.05;
      m.points.push_back(pt);
    }
    arr.markers.push_back(std::move(m));
  }

  visualization_msgs::msg::Marker opt;
  opt.header.frame_id = frame_id;
  opt.header.stamp = stamp;
  opt.ns = "mppi_optimal";
  opt.id = 0;
  opt.type = visualization_msgs::msg::Marker::LINE_STRIP;
  opt.action = visualization_msgs::msg::Marker::ADD;
  opt.scale.x = 0.04;
  opt.color.r = 0.1F;
  opt.color.g = 1.0F;
  opt.color.b = 0.2F;
  opt.color.a = 0.95F;
  for (const auto& p : res.optimal_trajectory) {
    geometry_msgs::msg::Point pt;
    pt.x = p.x;
    pt.y = p.y;
    pt.z = 0.08;
    opt.points.push_back(pt);
  }
  arr.markers.push_back(std::move(opt));
  rollout_pub_->publish(arr);
}

}  // namespace nav2_terrain_plugins

PLUGINLIB_EXPORT_CLASS(nav2_terrain_plugins::LeggedMPPIController, nav2_core::Controller)
