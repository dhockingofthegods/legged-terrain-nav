#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "footstep_feasibility/footstep_feasibility_core.hpp"
#include "terrain_elevation_mapping/grid_map_converter.hpp"
#include "terrain_nav_msgs/msg/footstep_plan.hpp"
#include "terrain_nav_msgs/msg/terrain_grid.hpp"
#include "terrain_nav_msgs/msg/terrain_hints.hpp"

namespace footstep_feasibility {

class FootstepFeasibilityNode : public rclcpp::Node {
 public:
  FootstepFeasibilityNode() : Node("footstep_feasibility_node") {
    FootstepConfig cfg;
    const auto gait_mode_str = declare_parameter<std::string>("robot_gait_mode", "biped");
    cfg.gait_mode = (gait_mode_str == "quadruped") ? RobotGaitMode::kQuadruped4Foot
                                                   : RobotGaitMode::kBiped2Foot;
    cfg.step_period_sec = declare_parameter<double>("step_period_sec", 0.40);
    cfg.hip_half_width_m = declare_parameter<double>("hip_half_width_m", 0.118);
    cfg.hip_half_length_m = declare_parameter<double>("hip_half_length_m", 0.193);
    cfg.snap_radius_m = declare_parameter<double>("snap_radius_m", 0.14);
    cfg.min_interfoot_dist_m = declare_parameter<double>("min_interfoot_dist_m", 0.16);
    cfg.min_foothold_score = declare_parameter<double>("min_foothold_score", 0.25);
    cfg.enable_cbf_qp = declare_parameter<bool>("enable_cbf_qp", true);
    cfg.cbf_alpha = declare_parameter<double>("cbf_alpha", 2.5);
    cfg.cbf_safety_margin_m = declare_parameter<double>("cbf_safety_margin_m", 0.10);
    step_period_sec_ = cfg.step_period_sec;
    core_ = std::make_unique<FootstepFeasibilityCore>(cfg);

    const auto odom_topic = declare_parameter<std::string>("topics.odom", "/odometry/high_rate");
    const auto cmd_in_topic = declare_parameter<std::string>("topics.cmd_vel_raw", "/cmd_vel_raw");
    const auto cmd_out_topic =
        declare_parameter<std::string>("topics.cmd_vel_safe", "/cmd_vel_safe");
    const auto stance_topic =
        declare_parameter<std::string>("topics.stance_foot", "/foot_contacts/stance_point");

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic, rclcpp::SensorDataQoS(),
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) { onOdom(msg); });

    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        cmd_in_topic, 10,
        [this](const geometry_msgs::msg::Twist::SharedPtr msg) { onCmdVel(msg); });

    stance_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
        stance_topic, rclcpp::SensorDataQoS(),
        [this](const geometry_msgs::msg::PointStamped::SharedPtr msg) { onStanceFoot(msg); });

    base_grid_sub_ = create_subscription<terrain_nav_msgs::msg::TerrainGrid>(
        "/terrain/grid", rclcpp::SensorDataQoS(),
        [this](const terrain_nav_msgs::msg::TerrainGrid::SharedPtr msg) {
          auto m = terrain_elevation_mapping::fromTerrainGridMsg(*msg);
          if (m) {
            std::lock_guard<std::mutex> lock(mutex_);
            base_map_ = std::move(m);
            map_frame_ = msg->header.frame_id;
          }
        });

    foothold_grid_sub_ = create_subscription<terrain_nav_msgs::msg::TerrainGrid>(
        "/terrain/foothold_grid", rclcpp::SensorDataQoS(),
        [this](const terrain_nav_msgs::msg::TerrainGrid::SharedPtr msg) {
          auto m = terrain_elevation_mapping::fromTerrainGridMsg(*msg);
          if (m) {
            std::lock_guard<std::mutex> lock(mutex_);
            foothold_map_ = std::move(m);
          }
        });

    cmd_safe_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_out_topic, 10);
    plan_pub_ =
        create_publisher<terrain_nav_msgs::msg::FootstepPlan>("/navigation/footstep_plan", 10);
    hints_pub_ =
        create_publisher<terrain_nav_msgs::msg::TerrainHints>("/navigation/terrain_hints", 10);
    marker_pub_ =
        create_publisher<visualization_msgs::msg::MarkerArray>("/navigation/footstep_markers", 10);

    const double rate_hz = declare_parameter<double>("filter_rate_hz", 25.0);
    const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, rate_hz));
    last_step_switch_time_ = now();
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        [this]() { onTimer(); });

    RCLCPP_INFO(get_logger(), "footstep_feasibility_node ready (%s -> %s, gait=%s, cbf_qp=%s)",
                cmd_in_topic.c_str(), cmd_out_topic.c_str(), gait_mode_str.c_str(),
                cfg.enable_cbf_qp ? "on" : "off");
  }

 private:
  void onOdom(const nav_msgs::msg::Odometry::SharedPtr& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    state_.x = msg->pose.pose.position.x;
    state_.y = msg->pose.pose.position.y;
    state_.yaw = tf2::getYaw(msg->pose.pose.orientation);
    state_.vx = msg->twist.twist.linear.x;
    state_.vy = msg->twist.twist.linear.y;
    state_.wz = msg->twist.twist.angular.z;
    has_odom_ = true;
    if (msg->header.frame_id.size() > 0 && map_frame_.empty()) {
      map_frame_ = msg->header.frame_id;
    }
  }

  void onCmdVel(const geometry_msgs::msg::Twist::SharedPtr& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    cmd_raw_.vx = msg->linear.x;
    cmd_raw_.vy = msg->linear.y;
    cmd_raw_.wz = msg->angular.z;
    last_cmd_time_ = now();
  }

  void onStanceFoot(const geometry_msgs::msg::PointStamped::SharedPtr& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    stance_obs_.valid = true;
    stance_obs_.x = msg->point.x;
    stance_obs_.y = msg->point.y;
    stance_obs_.z = msg->point.z;
    last_stance_time_ = now();

    if (has_odom_) {
      // Determine lateral body-frame side of stance foot (+y left -> 0, -y right -> 1)
      const double dx = msg->point.x - state_.x;
      const double dy = msg->point.y - state_.y;
      const double y_body = -std::sin(state_.yaw) * dx + std::cos(state_.yaw) * dy;
      if (std::abs(y_body) > 0.03) {
        const std::uint8_t detected_stance = (y_body > 0.0) ? 0 : 1;
        stance_obs_.stance_foot_id = detected_stance;
        next_foot_ = static_cast<std::uint8_t>((detected_stance + 1) % 2);
        last_step_switch_time_ = last_stance_time_;
      }
    }
  }

  void onTimer() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!has_odom_) {
      return;
    }

    const auto t_now = now();
    // Command watchdog: zero out stale commands > 0.5 s
    nav2_terrain_plugins::ControlCmd active_cmd = cmd_raw_;
    if ((t_now - last_cmd_time_).seconds() > 0.5) {
      active_cmd = nav2_terrain_plugins::ControlCmd{};
    }

    // Invalidate stale stance observation > 0.5 s and advance phase by step period if uncontacted
    if (stance_obs_.valid && (t_now - last_stance_time_).seconds() > 0.5) {
      stance_obs_.valid = false;
    }
    if (!stance_obs_.valid && (t_now - last_step_switch_time_).seconds() >= step_period_sec_) {
      next_foot_ = static_cast<std::uint8_t>((next_foot_ + 1) % 2);
      last_step_switch_time_ = t_now;
    }

    const auto res = core_->evaluate(
        foothold_map_.get(), base_map_.get(), state_, active_cmd, next_foot_,
        stance_obs_, has_prev_safe_cmd_ ? &prev_safe_cmd_ : nullptr);
    prev_safe_cmd_ = res.cmd_safe;
    has_prev_safe_cmd_ = true;

    geometry_msgs::msg::Twist safe_msg;
    safe_msg.linear.x = res.cmd_safe.vx;
    safe_msg.linear.y = res.cmd_safe.vy;
    safe_msg.angular.z = res.cmd_safe.wz;
    cmd_safe_pub_->publish(safe_msg);

    const auto stamp = t_now;
    terrain_nav_msgs::msg::FootstepPlan plan_msg;
    plan_msg.header.frame_id = map_frame_;
    plan_msg.header.stamp = stamp;
    plan_msg.safe_to_proceed = res.safe_to_proceed;

    visualization_msgs::msg::MarkerArray markers;
    int id = 0;
    for (const auto& s : res.steps) {
      terrain_nav_msgs::msg::Footstep fs;
      fs.foot_id = s.foot_id;
      fs.pose.position.x = s.x;
      fs.pose.position.y = s.y;
      fs.pose.position.z = s.z;
      tf2::Quaternion q;
      q.setRPY(0.0, 0.0, s.yaw);
      fs.pose.orientation = tf2::toMsg(q);
      fs.foothold_score = s.foothold_score;
      fs.step_height = s.step_height;
      fs.is_snapped = s.is_snapped;
      fs.is_feasible = s.is_feasible;
      plan_msg.steps.push_back(fs);

      visualization_msgs::msg::Marker mk;
      mk.header = plan_msg.header;
      mk.ns = "footsteps";
      mk.id = id++;
      mk.type = visualization_msgs::msg::Marker::CUBE;
      mk.action = visualization_msgs::msg::Marker::ADD;
      mk.pose = fs.pose;
      mk.pose.position.z += 0.015;
      mk.scale.x = 0.20;
      mk.scale.y = 0.09;
      mk.scale.z = 0.02;
      mk.color.a = 0.85F;
      if (!s.is_feasible) {
        mk.color.r = 1.0F;
        mk.color.g = 0.1F;
        mk.color.b = 0.1F;
      } else if (s.foot_id % 2 == 0) {
        mk.color.r = 0.1F;
        mk.color.g = 0.5F;
        mk.color.b = 1.0F;
      } else {
        mk.color.r = 1.0F;
        mk.color.g = 0.55F;
        mk.color.b = 0.1F;
      }
      markers.markers.push_back(std::move(mk));
    }
    plan_pub_->publish(plan_msg);
    marker_pub_->publish(markers);

    terrain_nav_msgs::msg::TerrainHints hints_msg;
    hints_msg.header = plan_msg.header;
    hints_msg.recommended_swing_height = res.hints.recommended_swing_height;
    hints_msg.step_height_ahead = res.hints.step_height_ahead;
    hints_msg.local_slope_rad = res.hints.local_slope_rad;
    hints_msg.foothold_confidence = res.hints.foothold_confidence;
    hints_msg.recommended_gait = res.hints.recommended_gait;
    hints_pub_->publish(hints_msg);
  }

  std::mutex mutex_;
  std::unique_ptr<FootstepFeasibilityCore> core_;
  std::shared_ptr<terrain_elevation_mapping::TerrainMap> base_map_;
  std::shared_ptr<terrain_elevation_mapping::TerrainMap> foothold_map_;
  nav2_terrain_plugins::RobotState2D state_{};
  nav2_terrain_plugins::ControlCmd cmd_raw_{};
  nav2_terrain_plugins::ControlCmd prev_safe_cmd_{};
  StanceFootObservation stance_obs_{};
  rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_stance_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_step_switch_time_{0, 0, RCL_ROS_TIME};
  double step_period_sec_{0.40};
  std::string map_frame_{"odom"};
  bool has_odom_{false};
  bool has_prev_safe_cmd_{false};
  std::uint8_t next_foot_{0};

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr stance_sub_;
  rclcpp::Subscription<terrain_nav_msgs::msg::TerrainGrid>::SharedPtr base_grid_sub_;
  rclcpp::Subscription<terrain_nav_msgs::msg::TerrainGrid>::SharedPtr foothold_grid_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_safe_pub_;
  rclcpp::Publisher<terrain_nav_msgs::msg::FootstepPlan>::SharedPtr plan_pub_;
  rclcpp::Publisher<terrain_nav_msgs::msg::TerrainHints>::SharedPtr hints_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace footstep_feasibility

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<footstep_feasibility::FootstepFeasibilityNode>());
  rclcpp::shutdown();
  return 0;
}
