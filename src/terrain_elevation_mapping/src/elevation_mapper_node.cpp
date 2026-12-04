#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "terrain_elevation_mapping/elevation_mapper.hpp"
#include "terrain_elevation_mapping/grid_map_converter.hpp"
#include "terrain_elevation_mapping/traversability_analyzer.hpp"
#include "terrain_nav_msgs/msg/terrain_grid.hpp"

namespace terrain_elevation_mapping {

class ElevationMapperNode : public rclcpp::Node {
 public:
  ElevationMapperNode() : Node("elevation_mapper_node") {
    map_frame_ = declare_parameter<std::string>("map_frame", "odom");
    robot_profile_name_ = declare_parameter<std::string>("robot_profile", "unitree_g1");

    ElevationMapperConfig cfg;
    cfg.map_length_x_m = declare_parameter<double>("map_length_x_m", 8.0);
    cfg.map_length_y_m = declare_parameter<double>("map_length_y_m", 8.0);
    cfg.resolution_m = declare_parameter<double>("resolution_m", 0.04);
    cfg.enable_near_field_map = declare_parameter<bool>("enable_near_field_map", true);
    cfg.near_length_x_m = declare_parameter<double>("near_length_x_m", 3.0);
    cfg.near_length_y_m = declare_parameter<double>("near_length_y_m", 3.0);
    cfg.near_resolution_m = declare_parameter<double>("near_resolution_m", 0.025);
    cfg.rgbd_min_range_m = declare_parameter<double>("rgbd_min_range_m", 0.4);
    cfg.rgbd_max_range_m = declare_parameter<double>("rgbd_max_range_m", 3.5);
    cfg.lidar_min_range_m = declare_parameter<double>("lidar_min_range_m", 0.8);
    cfg.lidar_max_range_m = declare_parameter<double>("lidar_max_range_m", 12.0);
    cfg.enable_stance_z_compensation =
        declare_parameter<bool>("enable_stance_z_compensation", true);
    cfg.enable_visibility_cleanup = declare_parameter<bool>("enable_visibility_cleanup", true);
    cfg.visibility_ray_stride = declare_parameter<int>("visibility_ray_stride", 2);
    cfg.visibility_clear_confirm_rays =
        declare_parameter<int>("visibility_clear_confirm_rays", 2);
    cfg.new_obstacle_confirm_hits =
        declare_parameter<int>("new_obstacle_confirm_hits", 2);
    active_sensor_radius_m_ = declare_parameter<double>("active_sensor_radius_m", 4.5);

    RobotTerrainProfile profile =
        (robot_profile_name_ == "unitree_go2")
            ? RobotTerrainProfile::unitreeGo2()
            : RobotTerrainProfile::unitreeG1();
    profile.max_slope_rad =
        declare_parameter<double>("traversability.max_slope_deg",
                                  profile.max_slope_rad * 180.0 / M_PI) *
        M_PI / 180.0;
    profile.lethal_slope_rad =
        declare_parameter<double>("traversability.lethal_slope_deg",
                                  profile.lethal_slope_rad * 180.0 / M_PI) *
        M_PI / 180.0;
    profile.max_step_m =
        declare_parameter<double>("traversability.max_step_m", profile.max_step_m);
    profile.lethal_step_m =
        declare_parameter<double>("traversability.lethal_step_m", profile.lethal_step_m);
    profile.edge_erosion_m =
        declare_parameter<double>("traversability.edge_erosion_m", profile.edge_erosion_m);
    profile.min_head_clearance_m =
        declare_parameter<double>("traversability.min_head_clearance_m",
                                  profile.min_head_clearance_m);

    mapper_ = std::make_unique<ElevationMapper>(cfg);
    analyzer_ = std::make_unique<TraversabilityAnalyzer>(profile);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    const auto odom_topic = declare_parameter<std::string>("topics.odom", "/odometry/high_rate");
    const auto rgbd_topic = declare_parameter<std::string>("topics.rgbd", "/rgbd/points");
    const auto lidar_topic = declare_parameter<std::string>("topics.lidar", "/lidar/points");
    const auto stance_topic =
        declare_parameter<std::string>("topics.stance_foot", "/foot_contacts/stance_point");

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic, rclcpp::SensorDataQoS(),
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) { onOdom(msg); });

    rgbd_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        rgbd_topic, rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) { onCloud(msg, true); });

    lidar_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        lidar_topic, rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) { onCloud(msg, false); });

    stance_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
        stance_topic, rclcpp::SensorDataQoS(),
        [this](const geometry_msgs::msg::PointStamped::SharedPtr msg) { onStanceFoot(msg); });

    terrain_pub_ = create_publisher<terrain_nav_msgs::msg::TerrainGrid>("/terrain/grid", 10);
    foothold_pub_ =
        create_publisher<terrain_nav_msgs::msg::TerrainGrid>("/terrain/foothold_grid", 10);
    occ_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/terrain/occupancy", 10);
    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/terrain/elevation_cloud", 10);

#ifdef HAVE_GRID_MAP
    grid_map_pub_ = create_publisher<grid_map_msgs::msg::GridMap>("/elevation_map", 10);
#endif

    const double publish_hz = declare_parameter<double>("publish_rate_hz", 20.0);
    const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, publish_hz));
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        [this]() { onPublishTimer(); });

    RCLCPP_INFO(get_logger(),
                "elevation_mapper_node initialized (profile=%s, map=%.1fx%.1f@%.3fm, odom=%s)",
                profile.name.c_str(), cfg.map_length_x_m, cfg.map_length_y_m, cfg.resolution_m,
                odom_topic.c_str());
  }

 private:
  void onOdom(const nav_msgs::msg::Odometry::SharedPtr& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    robot_pos_.x() = msg->pose.pose.position.x;
    robot_pos_.y() = msg->pose.pose.position.y;
    robot_pos_.z() = msg->pose.pose.position.z;
    has_odom_ = true;

    const auto& cov = msg->pose.covariance;
    pose_cov_.var_z = (cov[14] > 0.0) ? cov[14] : 1.0e-4;
    pose_cov_.var_roll = (cov[21] > 0.0) ? cov[21] : 1.0e-4;
    pose_cov_.var_pitch = (cov[28] > 0.0) ? cov[28] : 1.0e-4;
  }

  void onStanceFoot(const geometry_msgs::msg::PointStamped::SharedPtr& msg) {
    geometry_msgs::msg::PointStamped pt_world = *msg;
    if (!msg->header.frame_id.empty() && msg->header.frame_id != map_frame_) {
      try {
        pt_world = tf_buffer_->transform(*msg, map_frame_, tf2::durationFromSec(0.02));
      } catch (const tf2::TransformException&) {
        return;
      }
    }
    std::lock_guard<std::mutex> lock(mutex_);
    mapper_->applyStanceFootZCompensation(pt_world.point.x, pt_world.point.y, pt_world.point.z);
  }

  void onCloud(const sensor_msgs::msg::PointCloud2::SharedPtr& msg, bool is_rgbd) {
    Eigen::Isometry3d t_world_sensor = Eigen::Isometry3d::Identity();
    const bool transformed = (!msg->header.frame_id.empty() && msg->header.frame_id != map_frame_);
    if (transformed) {
      try {
        const auto tf_stamped = tf_buffer_->lookupTransform(
            map_frame_, msg->header.frame_id, msg->header.stamp, tf2::durationFromSec(0.05));
        t_world_sensor = tf2::transformToEigen(tf_stamped.transform);
      } catch (const tf2::TransformException& ex_ts) {
        try {
          const auto tf_latest =
              tf_buffer_->lookupTransform(map_frame_, msg->header.frame_id, tf2::TimePointZero);
          t_world_sensor = tf2::transformToEigen(tf_latest.transform);
          RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 5000,
                                "TF timestamp fallback (%s -> %s): %s",
                                msg->header.frame_id.c_str(), map_frame_.c_str(), ex_ts.what());
        } catch (const tf2::TransformException& ex) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                               "TF lookup failed (%s -> %s): %s",
                               msg->header.frame_id.c_str(), map_frame_.c_str(), ex.what());
          return;
        }
      }
    }

    std::vector<SensorPoint> world_pts;
    world_pts.reserve(static_cast<std::size_t>(msg->width) * static_cast<std::size_t>(msg->height));

    sensor_msgs::PointCloud2ConstIterator<float> ix(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iy(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iz(*msg, "z");

    for (; ix != ix.end(); ++ix, ++iy, ++iz) {
      if (!std::isfinite(*ix) || !std::isfinite(*iy) || !std::isfinite(*iz)) {
        continue;
      }
      const Eigen::Vector3d p_w = t_world_sensor * Eigen::Vector3d(*ix, *iy, *iz);
      world_pts.push_back(SensorPoint{static_cast<float>(p_w.x()),
                                      static_cast<float>(p_w.y()),
                                      static_cast<float>(p_w.z())});
    }

    const rclcpp::Time stamp(msg->header.stamp);
    std::lock_guard<std::mutex> lock(mutex_);
    if (!has_odom_ && transformed) {
      robot_pos_ = t_world_sensor.translation();
    }
    const double t_sec = stamp.seconds();
    const double dt = (last_update_sec_ > 0.0 && t_sec > last_update_sec_)
                          ? std::min(0.5, t_sec - last_update_sec_)
                          : 0.05;
    last_update_sec_ = t_sec;

    const Eigen::Vector3d sensor_origin =
        transformed ? Eigen::Vector3d(t_world_sensor.translation())
                    : Eigen::Vector3d(robot_pos_ + Eigen::Vector3d(0.0, 0.0, 0.25));
    if (is_rgbd) {
      mapper_->integrateRgbdCloud(world_pts, sensor_origin, robot_pos_, pose_cov_, dt);
    } else {
      mapper_->integrateLidarCloud(world_pts, sensor_origin, robot_pos_, pose_cov_, dt);
    }
    dirty_ = true;
  }

  void onPublishTimer() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!dirty_) {
      return;
    }
    const auto stamp = now();
    analyzer_->analyze(mapper_->map(), robot_pos_.x(), robot_pos_.y(), active_sensor_radius_m_);
    terrain_pub_->publish(toTerrainGridMsg(mapper_->map(), map_frame_, stamp));
    occ_pub_->publish(toOccupancyGridMsg(mapper_->map(), map_frame_, stamp));
    cloud_pub_->publish(toColoredPointCloudMsg(mapper_->map(), map_frame_, stamp));

    if (mapper_->hasNearFieldMap()) {
      analyzer_->analyze(mapper_->nearFieldMap(), robot_pos_.x(), robot_pos_.y(), 1.5);
      foothold_pub_->publish(toTerrainGridMsg(
          mapper_->nearFieldMap(), map_frame_, stamp,
          {"elevation", "slope", "step_height", "traversability_base", "foothold_score"}));
    }

#ifdef HAVE_GRID_MAP
    grid_map_pub_->publish(toGridMapMsg(mapper_->map(), map_frame_, stamp));
#endif
    dirty_ = false;
  }

  std::string map_frame_;
  std::string robot_profile_name_;
  double active_sensor_radius_m_{4.5};

  std::mutex mutex_;
  std::unique_ptr<ElevationMapper> mapper_;
  std::unique_ptr<TraversabilityAnalyzer> analyzer_;
  Eigen::Vector3d robot_pos_{Eigen::Vector3d::Zero()};
  PoseUncertainty pose_cov_{};
  bool has_odom_{false};
  bool dirty_{false};
  double last_update_sec_{0.0};

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr rgbd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr stance_sub_;

  rclcpp::Publisher<terrain_nav_msgs::msg::TerrainGrid>::SharedPtr terrain_pub_;
  rclcpp::Publisher<terrain_nav_msgs::msg::TerrainGrid>::SharedPtr foothold_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr occ_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
#ifdef HAVE_GRID_MAP
  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr grid_map_pub_;
#endif
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace terrain_elevation_mapping

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<terrain_elevation_mapping::ElevationMapperNode>());
  rclcpp::shutdown();
  return 0;
}
