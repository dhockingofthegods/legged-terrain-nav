#include "terrain_elevation_mapping/elevation_mapper.hpp"

#include <algorithm>
#include <cmath>

namespace terrain_elevation_mapping {

ElevationMapper::ElevationMapper(const ElevationMapperConfig& config)
    : config_(config),
      map_(config.map_length_x_m, config.map_length_y_m, config.resolution_m),
      near_map_(config.near_length_x_m, config.near_length_y_m, config.near_resolution_m) {}

void ElevationMapper::reset() {
  map_.clearAll();
  if (config_.enable_near_field_map) {
    near_map_.clearAll();
  }
}

void ElevationMapper::integrateRgbdCloud(const std::vector<SensorPoint>& points_world,
                                         const Eigen::Vector3d& sensor_origin_world,
                                         const Eigen::Vector3d& robot_pos_world,
                                         const PoseUncertainty& pose_cov,
                                         double dt_sec) {
  integratePointsIntoGrid(map_, points_world, sensor_origin_world, robot_pos_world, pose_cov,
                          dt_sec, config_.rgbd_min_range_m, config_.rgbd_max_range_m, true);
  if (config_.enable_near_field_map) {
    integratePointsIntoGrid(near_map_, points_world, sensor_origin_world, robot_pos_world, pose_cov,
                            dt_sec, config_.rgbd_min_range_m, config_.rgbd_max_range_m, true);
  }
  if (config_.enable_visibility_cleanup) {
    raycastVisibilityOnGrid(map_, sensor_origin_world, points_world, config_.rgbd_min_range_m,
                            config_.rgbd_max_range_m);
  }
}

void ElevationMapper::integrateLidarCloud(const std::vector<SensorPoint>& points_world,
                                          const Eigen::Vector3d& sensor_origin_world,
                                          const Eigen::Vector3d& robot_pos_world,
                                          const PoseUncertainty& pose_cov,
                                          double dt_sec) {
  integratePointsIntoGrid(map_, points_world, sensor_origin_world, robot_pos_world, pose_cov,
                          dt_sec, config_.lidar_min_range_m, config_.lidar_max_range_m, false);
  if (config_.enable_near_field_map) {
    integratePointsIntoGrid(near_map_, points_world, sensor_origin_world, robot_pos_world, pose_cov,
                            dt_sec, config_.lidar_min_range_m, config_.lidar_max_range_m, false);
  }
  if (config_.enable_visibility_cleanup) {
    raycastVisibilityOnGrid(map_, sensor_origin_world, points_world, config_.lidar_min_range_m,
                            config_.lidar_max_range_m);
  }
}

void ElevationMapper::integratePointsIntoGrid(TerrainMap& grid,
                                              const std::vector<SensorPoint>& points_world,
                                              const Eigen::Vector3d& sensor_origin_world,
                                              const Eigen::Vector3d& robot_pos_world,
                                              const PoseUncertainty& pose_cov,
                                              double dt_sec,
                                              double min_range_m,
                                              double max_range_m,
                                              bool is_rgbd) {
  grid.move(robot_pos_world.x(), robot_pos_world.y());

  const std::size_t idx_elev = grid.layerIndex("elevation");
  const bool has_ceil = grid.hasLayer("ceiling_elevation");
  const std::size_t idx_ceil = has_ceil ? grid.layerIndex("ceiling_elevation") : 0;
  const std::size_t idx_var = grid.layerIndex("variance");
  const std::size_t idx_upper = grid.layerIndex("upper_hit_count");
  const std::size_t idx_clear = grid.layerIndex("ray_clear_count");

  // Time prediction: inflate existing finite variances
  if (dt_sec > 0.0 && config_.process_noise_var_per_sec > 0.0) {
    const float q_add = static_cast<float>(config_.process_noise_var_per_sec * dt_sec);
    const float max_v = static_cast<float>(config_.max_variance);
    for (int gy = 0; gy < grid.sizeY(); ++gy) {
      for (int gx = 0; gx < grid.sizeX(); ++gx) {
        float& v = grid.at(idx_var, gx, gy);
        if (std::isfinite(v)) {
          v = std::min(max_v, v + q_add);
        }
      }
    }
  }

  const double min_r2 = min_range_m * min_range_m;
  const double max_r2 = max_range_m * max_range_m;
  const double max_z = robot_pos_world.z() + config_.max_height_above_robot_m;
  const double min_var = config_.min_variance;
  const double max_var = config_.max_variance;
  const double maha_thresh = config_.mahalanobis_thresh;

  for (const auto& pt : points_world) {
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
      continue;
    }
    if (pt.z > max_z) {
      continue;
    }

    const double sx = pt.x - sensor_origin_world.x();
    const double sy = pt.y - sensor_origin_world.y();
    const double sz = pt.z - sensor_origin_world.z();
    const double r2 = sx * sx + sy * sy + sz * sz;
    if (r2 < min_r2 || r2 > max_r2) {
      continue;
    }

    int gx = 0;
    int gy = 0;
    if (!grid.worldToGrid(pt.x, pt.y, gx, gy)) {
      continue;
    }

    const double r = std::sqrt(r2);
    double sigma_sensor = 0.0;
    if (is_rgbd) {
      sigma_sensor = config_.rgbd_sigma_a_m + config_.rgbd_sigma_b_per_m * r2;
    } else {
      sigma_sensor = config_.lidar_sigma_a_m + config_.lidar_sigma_b_per_m * r;
    }

    const double rx = pt.x - robot_pos_world.x();
    const double ry = pt.y - robot_pos_world.y();
    double sigma_m2 = sigma_sensor * sigma_sensor + pose_cov.var_z +
                      ry * ry * pose_cov.var_roll + rx * rx * pose_cov.var_pitch;
    sigma_m2 = std::clamp(sigma_m2, min_var, max_var);

    float& h_cell = grid.at(idx_elev, gx, gy);
    float& v_cell = grid.at(idx_var, gx, gy);
    float& upper_hits = grid.at(idx_upper, gx, gy);
    float& clear_cnt = grid.at(idx_clear, gx, gy);

    if (!std::isfinite(h_cell) || !std::isfinite(v_cell)) {
      h_cell = pt.z;
      v_cell = static_cast<float>(sigma_m2);
      upper_hits = 0.0F;
      clear_cnt = 0.0F;
      continue;
    }

    // Classify points high above an already-observed floor cell as overhead structure
    // (bridges, beams, lintels) rather than overwriting ground elevation.
    if (config_.enable_overhang_clearance && has_ceil &&
        (static_cast<double>(pt.z) - static_cast<double>(h_cell)) >= config_.overhang_min_gap_m) {
      float& c_cell = grid.at(idx_ceil, gx, gy);
      c_cell = std::isfinite(c_cell) ? std::min(c_cell, pt.z) : pt.z;
      continue;
    }

    const double h_prev = static_cast<double>(h_cell);
    const double v_prev = static_cast<double>(v_cell);
    const double innov = static_cast<double>(pt.z) - h_prev;
    const double denom_var = v_prev + sigma_m2;
    const double d_maha = std::abs(innov) / std::sqrt(std::max(1.0e-12, denom_var));

    if (d_maha <= maha_thresh) {
      // Standard 1D Kalman update
      const double h_new = (v_prev * pt.z + sigma_m2 * h_prev) / denom_var;
      const double v_new = std::max(min_var, (v_prev * sigma_m2) / denom_var);
      h_cell = static_cast<float>(h_new);
      v_cell = static_cast<float>(v_new);
      upper_hits = 0.0F;
      clear_cnt = 0.0F;
    } else if (innov > 0.0) {
      // Potential new higher obstacle: confirm with repeated hits before promoting
      clear_cnt = 0.0F;
      upper_hits += 1.0F;
      if (static_cast<int>(upper_hits) >= config_.new_obstacle_confirm_hits) {
        h_cell = pt.z;
        v_cell = static_cast<float>(sigma_m2);
        upper_hits = 0.0F;
      }
    } else if (innov < -0.25) {
      // Deep drop below a tall obstacle (> climbable stair riser): confirm repeated
      // consistent lower ground hits when a dynamic obstacle moves away, while
      // protecting 13-22 cm stair riser boundaries.
      clear_cnt += 1.0F;
      if (static_cast<int>(clear_cnt) >= std::max(3, config_.visibility_clear_confirm_rays)) {
        h_cell = pt.z;
        v_cell = static_cast<float>(sigma_m2);
        upper_hits = 0.0F;
        clear_cnt = 0.0F;
      }
    } else {
      // Mild lower outlier (e.g. stair riser boundary): ignore to protect stair geometry
    }
  }
}

double ElevationMapper::applyStanceFootZCompensation(double foot_x, double foot_y,
                                                     double measured_foot_sole_z) {
  if (!config_.enable_stance_z_compensation || !std::isfinite(measured_foot_sole_z)) {
    return 0.0;
  }
  const float h_map = map_.sampleNearestWorld("elevation", foot_x, foot_y);
  if (!std::isfinite(h_map)) {
    return 0.0;
  }

  const double dz = measured_foot_sole_z - static_cast<double>(h_map);
  if (std::abs(dz) > config_.stance_z_max_gate_m) {
    return 0.0;
  }

  const float applied_dz = static_cast<float>(config_.stance_z_alpha * dz);
  map_.shiftElevation(applied_dz);
  if (config_.enable_near_field_map) {
    near_map_.shiftElevation(applied_dz);
  }
  return static_cast<double>(applied_dz);
}

int ElevationMapper::raycastVisibilityCleanup(const Eigen::Vector3d& sensor_origin_world,
                                              const std::vector<SensorPoint>& endpoints_world,
                                              double min_range_m,
                                              double max_range_m) {
  int cleared = raycastVisibilityOnGrid(map_, sensor_origin_world, endpoints_world, min_range_m,
                                        max_range_m);
  if (config_.enable_near_field_map) {
    // Near-field map is only 1.8x1.8m around feet; skip redundant full-density raycast
    const int saved_stride = config_.visibility_ray_stride;
    (void)saved_stride;
    raycastVisibilityOnGrid(near_map_, sensor_origin_world, endpoints_world, min_range_m,
                            std::min(max_range_m, 1.8));
  }
  return cleared;
}

int ElevationMapper::raycastVisibilityOnGrid(TerrainMap& grid,
                                             const Eigen::Vector3d& sensor_origin_world,
                                             const std::vector<SensorPoint>& endpoints_world,
                                             double min_range_m,
                                             double max_range_m) {
  const std::size_t idx_elev = grid.layerIndex("elevation");
  const std::size_t idx_var = grid.layerIndex("variance");
  const std::size_t idx_upper = grid.layerIndex("upper_hit_count");
  const std::size_t idx_clear = grid.layerIndex("ray_clear_count");

  const double res = grid.resolution();
  const double min_x = grid.centerX() - 0.5 * grid.lengthX();
  const double min_y = grid.centerY() - 0.5 * grid.lengthY();
  const double min_r2 = min_range_m * min_range_m;
  const double max_r2 = max_range_m * max_range_m;
  const int stride = std::max(1, config_.visibility_ray_stride);
  const float clearance = static_cast<float>(config_.visibility_clearance_m);
  const int confirm_rays = std::max(1, config_.visibility_clear_confirm_rays);

  int cleared_cells = 0;

  for (std::size_t i = 0; i < endpoints_world.size(); i += static_cast<std::size_t>(stride)) {
    const auto& ep = endpoints_world[i];
    if (!std::isfinite(ep.x) || !std::isfinite(ep.y) || !std::isfinite(ep.z)) {
      continue;
    }

    const double dx = ep.x - sensor_origin_world.x();
    const double dy = ep.y - sensor_origin_world.y();
    const double dz = ep.z - sensor_origin_world.z();
    const double r2 = dx * dx + dy * dy + dz * dz;
    if (r2 < min_r2 || r2 > max_r2) {
      continue;
    }

    const double xy_dist = std::hypot(dx, dy);
    if (xy_dist < 2.0 * res) {
      continue;
    }

    // Step along 2D ray with sub-cell spacing, stopping 2 cells short of endpoint
    const int n_steps = static_cast<int>(std::floor((xy_dist - 1.5 * res) / res));
    if (n_steps <= 1) {
      continue;
    }

    int last_gx = -1;
    int last_gy = -1;
    for (int s = 1; s <= n_steps; ++s) {
      const double t = (static_cast<double>(s) * res) / xy_dist;
      const double wx = sensor_origin_world.x() + t * dx;
      const double wy = sensor_origin_world.y() + t * dy;
      const double z_ray = sensor_origin_world.z() + t * dz;

      const int gx = static_cast<int>(std::floor((wx - min_x) / res));
      const int gy = static_cast<int>(std::floor((wy - min_y) / res));
      if (gx < 0 || gx >= grid.sizeX() || gy < 0 || gy >= grid.sizeY()) {
        continue;
      }
      if (gx == last_gx && gy == last_gy) {
        continue;
      }
      last_gx = gx;
      last_gy = gy;

      float& h_cell = grid.at(idx_elev, gx, gy);
      if (!std::isfinite(h_cell)) {
        continue;
      }

      if (h_cell > static_cast<float>(z_ray) + clearance) {
        float& cnt = grid.at(idx_clear, gx, gy);
        cnt += 1.0F;
        if (static_cast<int>(cnt) >= confirm_rays) {
          h_cell = TerrainMap::kNaN;
          grid.at(idx_var, gx, gy) = TerrainMap::kNaN;
          grid.at(idx_upper, gx, gy) = 0.0F;
          cnt = 0.0F;
          ++cleared_cells;
        }
      }
    }
  }

  return cleared_cells;
}

}  // namespace terrain_elevation_mapping
