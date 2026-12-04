#pragma once

#include <Eigen/Core>
#include <vector>

#include "terrain_elevation_mapping/terrain_map.hpp"

namespace terrain_elevation_mapping {

struct SensorPoint {
  float x{0.0F};
  float y{0.0F};
  float z{0.0F};
};

struct PoseUncertainty {
  double var_z{1.0e-4};
  double var_roll{1.0e-4};
  double var_pitch{1.0e-4};
};

struct ElevationMapperConfig {
  double map_length_x_m{8.0};
  double map_length_y_m{8.0};
  double resolution_m{0.05};

  bool enable_near_field_map{true};
  double near_length_x_m{1.6};
  double near_length_y_m{1.6};
  double near_resolution_m{0.025};

  // Sensor range gates
  double rgbd_min_range_m{0.4};
  double rgbd_max_range_m{3.5};
  double lidar_min_range_m{0.8};
  double lidar_max_range_m{12.0};
  double max_height_above_robot_m{1.6};

  // Sensor noise models
  // sigma_rgbd(d) = rgbd_sigma_a + rgbd_sigma_b * d^2
  double rgbd_sigma_a_m{0.005};
  double rgbd_sigma_b_per_m{0.004};
  // sigma_lidar(r) = lidar_sigma_a + lidar_sigma_b * r
  double lidar_sigma_a_m{0.015};
  double lidar_sigma_b_per_m{0.002};

  // 1D Kalman + Mahalanobis update
  double process_noise_var_per_sec{1.0e-4};
  double min_variance{1.6e-5};  // (0.004 m)^2
  double max_variance{0.25};
  double mahalanobis_thresh{3.0};
  int new_obstacle_confirm_hits{2};

  // Stance-foot Z-drift compensation
  bool enable_stance_z_compensation{true};
  double stance_z_alpha{0.35};
  double stance_z_max_gate_m{0.18};

  // 2.5D+ Overhang / ceiling clearance tracking
  bool enable_overhang_clearance{true};
  double overhang_min_gap_m{0.75};

  // Raycasting visibility cleanup
  bool enable_visibility_cleanup{true};
  double visibility_clearance_m{0.08};
  int visibility_clear_confirm_rays{2};
  int visibility_ray_stride{8};
};

class ElevationMapper {
 public:
  explicit ElevationMapper(const ElevationMapperConfig& config = ElevationMapperConfig{});

  void reset();

  void integrateRgbdCloud(const std::vector<SensorPoint>& points_world,
                          const Eigen::Vector3d& sensor_origin_world,
                          const Eigen::Vector3d& robot_pos_world,
                          const PoseUncertainty& pose_cov,
                          double dt_sec);

  void integrateLidarCloud(const std::vector<SensorPoint>& points_world,
                           const Eigen::Vector3d& sensor_origin_world,
                           const Eigen::Vector3d& robot_pos_world,
                           const PoseUncertainty& pose_cov,
                           double dt_sec);

  /// Compensates vertical SLAM/odometry Z-drift using the grounded stance foot height.
  double applyStanceFootZCompensation(double foot_x, double foot_y, double measured_foot_sole_z);

  /// Clears dynamic obstacles traversed by sensor rays.
  int raycastVisibilityCleanup(const Eigen::Vector3d& sensor_origin_world,
                               const std::vector<SensorPoint>& endpoints_world,
                               double min_range_m,
                               double max_range_m);

  TerrainMap& map() { return map_; }
  const TerrainMap& map() const { return map_; }

  bool hasNearFieldMap() const { return config_.enable_near_field_map; }
  TerrainMap& nearFieldMap() { return near_map_; }
  const TerrainMap& nearFieldMap() const { return near_map_; }

  const ElevationMapperConfig& config() const { return config_; }

 private:
  void integratePointsIntoGrid(TerrainMap& grid,
                               const std::vector<SensorPoint>& points_world,
                               const Eigen::Vector3d& sensor_origin_world,
                               const Eigen::Vector3d& robot_pos_world,
                               const PoseUncertainty& pose_cov,
                               double dt_sec,
                               double min_range_m,
                               double max_range_m,
                               bool is_rgbd);

  int raycastVisibilityOnGrid(TerrainMap& grid,
                              const Eigen::Vector3d& sensor_origin_world,
                              const std::vector<SensorPoint>& endpoints_world,
                              double min_range_m,
                              double max_range_m);

  ElevationMapperConfig config_;
  TerrainMap map_;
  TerrainMap near_map_;
};

}  // namespace terrain_elevation_mapping
