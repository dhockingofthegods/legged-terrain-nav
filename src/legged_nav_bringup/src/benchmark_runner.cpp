#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <numeric>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "footstep_feasibility/footstep_feasibility_core.hpp"
#include "nav2_terrain_plugins/legged_mppi_core.hpp"
#include "nav2_terrain_plugins/terrain_hybrid_astar_core.hpp"
#include "terrain_elevation_mapping/elevation_mapper.hpp"
#include "terrain_elevation_mapping/traversability_analyzer.hpp"

namespace {

using footstep_feasibility::FootstepConfig;
using footstep_feasibility::FootstepFeasibilityCore;
using nav2_terrain_plugins::ControlCmd;
using nav2_terrain_plugins::HybridAStarConfig;
using nav2_terrain_plugins::LeggedMPPIConfig;
using nav2_terrain_plugins::LeggedMPPICore;
using nav2_terrain_plugins::Pose2D;
using nav2_terrain_plugins::RobotState2D;
using nav2_terrain_plugins::TerrainHybridAStarCore;
using terrain_elevation_mapping::ElevationMapper;
using terrain_elevation_mapping::ElevationMapperConfig;
using terrain_elevation_mapping::PoseUncertainty;
using terrain_elevation_mapping::RobotTerrainProfile;
using terrain_elevation_mapping::SensorPoint;
using terrain_elevation_mapping::TerrainMap;
using terrain_elevation_mapping::TraversabilityAnalyzer;

enum class TerrainId {
  kSlopesRough = 0,
  kStairsPlatforms = 1,
  kNegativeObstacles = 2,
  kDynamicClutter = 3,
};

enum class BaselineId {
  kB1_Standard2D = 0,
  kB2_ElevationNoAnisoNoFootstep = 1,
  kB3_FullSystem = 2,
};

struct DynamicBox {
  double x{0.6};
  double y{-1.5};
  double half_x{0.20};
  double half_y{0.20};
  double height{0.55};
};

struct EpisodeScenario {
  TerrainId terrain;
  std::string terrain_name;
  Pose2D start;
  Pose2D goal;
  unsigned int seed;
};

double terrainHeightGT(TerrainId tid, double x, double y, const DynamicBox* dyn_box) {
  double z = 0.0;
  switch (tid) {
    case TerrainId::kSlopesRough: {
      // Smooth 13.5 deg cross-slope ramp with mild roughness & 2 side boulders
      const double ramp = std::clamp((x + 1.0) / 3.5, 0.0, 1.0);
      z = ramp * 0.85 + 0.02 * std::sin(2.5 * x) * std::cos(2.5 * y) +
          0.08 * std::sin(0.9 * y);
      if (std::hypot(x - 0.3, y + 0.55) < 0.30 || std::hypot(x - 1.1, y - 0.70) < 0.30) {
        z += 0.35;  // boulders
      }
      break;
    }
    case TerrainId::kStairsPlatforms: {
      // 4 stairs starting at x = -0.30, each 0.36 m deep, 0.13 m tall, leading to platform
      if (std::abs(y) > 1.15) {
        z = -0.45;  // side drop-offs outside stair corridor
      } else if (x >= -0.30 && x < 1.14) {
        const int step_idx = static_cast<int>(std::floor((x + 0.30) / 0.36)) + 1;
        z = 0.13 * static_cast<double>(std::clamp(step_idx, 1, 4));
      } else if (x >= 1.14) {
        z = 0.52;
      }
      break;
    }
    case TerrainId::kNegativeObstacles: {
      // Deep negative-obstacle pit directly along the straight line [0.1, 1.1] x [-0.55, 0.55]
      if (x >= 0.10 && x <= 1.10 && std::abs(y) <= 0.55) {
        z = -0.55;
      } else if (std::abs(y) > 1.95) {
        z = -0.55;
      }
      break;
    }
    case TerrainId::kDynamicClutter: {
      const double ramp = std::clamp((x + 1.2) / 3.6, 0.0, 1.0);
      z = 0.42 * ramp;
      if (dyn_box && std::abs(x - dyn_box->x) <= dyn_box->half_x &&
          std::abs(y - dyn_box->y) <= dyn_box->half_y) {
        z += dyn_box->height;
      }
      break;
    }
  }
  return z;
}

void terrainNormalGT(TerrainId tid, double x, double y, const DynamicBox* dyn_box,
                     double& nx, double& ny, double& nz) {
  const double eps = 0.08;
  const double dzdx = (terrainHeightGT(tid, x + eps, y, dyn_box) -
                       terrainHeightGT(tid, x - eps, y, dyn_box)) /
                      (2.0 * eps);
  const double dzdy = (terrainHeightGT(tid, x, y + eps, dyn_box) -
                       terrainHeightGT(tid, x, y - eps, dyn_box)) /
                      (2.0 * eps);
  const double inv_n = 1.0 / std::sqrt(dzdx * dzdx + dzdy * dzdy + 1.0);
  nx = -dzdx * inv_n;
  ny = -dzdy * inv_n;
  nz = 1.0 * inv_n;
}

std::vector<SensorPoint> sampleSyntheticSensors(TerrainId tid,
                                                const RobotState2D& state,
                                                double robot_z,
                                                const DynamicBox* dyn_box,
                                                std::mt19937& rng,
                                                bool is_rgbd) {
  std::vector<SensorPoint> pts;
  std::normal_distribution<double> noise(0.0, is_rgbd ? 0.005 : 0.010);

  if (is_rgbd) {
    // Near-field high-density RealSense-like wedge (0.025 m near feet, 0.05 m mid-field)
    auto samplePatch = [&](double max_r, double min_r, double step) {
      for (double dy = -max_r; dy <= max_r; dy += step) {
        for (double dx = -max_r; dx <= max_r; dx += step) {
          const double r = std::hypot(dx, dy);
          if (r < min_r || r > max_r) continue;
          const double ang =
              std::abs(TerrainHybridAStarCore::normalizeAngle(std::atan2(dy, dx) - state.yaw));
          if (ang > 0.90) continue;
          const double wx = state.x + dx;
          const double wy = state.y + dy;
          const double wz = terrainHeightGT(tid, wx, wy, dyn_box);
          if (wz < robot_z - 0.35 && r > 1.8) continue;
          pts.push_back(SensorPoint{static_cast<float>(wx), static_cast<float>(wy),
                                    static_cast<float>(wz + noise(rng))});
        }
      }
    };
    samplePatch(1.4, 0.20, 0.025);
    samplePatch(3.2, 1.40, 0.05);
  } else {
    // 360-deg 3D LiDAR coverage matched to 5 cm map resolution
    const double max_r = 4.2;
    const double step = 0.05;
    for (double dy = -max_r; dy <= max_r; dy += step) {
      for (double dx = -max_r; dx <= max_r; dx += step) {
        const double r = std::hypot(dx, dy);
        if (r < 0.35 || r > max_r) continue;
        const double wx = state.x + dx;
        const double wy = state.y + dy;
        const double wz = terrainHeightGT(tid, wx, wy, dyn_box);
        if (wz < robot_z - 0.35 && r > 1.8) continue;
        pts.push_back(SensorPoint{static_cast<float>(wx), static_cast<float>(wy),
                                  static_cast<float>(wz + noise(rng))});
      }
    }
  }
  return pts;
}

double percentile(std::vector<double> vals, double p) {
  if (vals.empty()) return 0.0;
  std::sort(vals.begin(), vals.end());
  const double idx = p * static_cast<double>(vals.size() - 1);
  const std::size_t lo = static_cast<std::size_t>(std::floor(idx));
  const std::size_t hi = std::min(vals.size() - 1, lo + 1);
  const double f = idx - static_cast<double>(lo);
  return vals[lo] * (1.0 - f) + vals[hi] * f;
}

struct EpisodeMetrics {
  bool success{false};
  bool fell{false};
  double max_roll_deg{0.0};
  double max_pitch_deg{0.0};
  int total_steps{0};
  int foothold_violations{0};
  double jerk_sq_sum{0.0};
  int jerk_samples{0};
  std::vector<double> m12_ms;
  std::vector<double> m3_global_ms;
  std::vector<double> m3_mppi_ms;
  std::vector<double> m4_footstep_ms;
};

EpisodeMetrics runEpisode(const EpisodeScenario& sc, BaselineId baseline) {
  EpisodeMetrics metrics;
  std::mt19937 rng(sc.seed);

  ElevationMapperConfig map_cfg;
  map_cfg.enable_visibility_cleanup = (baseline != BaselineId::kB1_Standard2D);
  map_cfg.enable_near_field_map = (baseline == BaselineId::kB3_FullSystem);
  map_cfg.new_obstacle_confirm_hits = 2;
  map_cfg.visibility_ray_stride = 8;
  ElevationMapper mapper(map_cfg);

  TraversabilityAnalyzer analyzer(RobotTerrainProfile::unitreeG1());

  HybridAStarConfig ha_cfg;
  ha_cfg.max_expansions = 12000;
  if (baseline == BaselineId::kB3_FullSystem) {
    ha_cfg.weight_roll = 14.0;
    ha_cfg.weight_pitch = 2.5;
    ha_cfg.max_roll_rad = 11.5 * M_PI / 180.0;
  } else {
    ha_cfg.weight_roll = 0.0;
    ha_cfg.weight_pitch = 0.0;
    ha_cfg.max_roll_rad = M_PI_2;
    ha_cfg.weight_sidestep = 0.4;
  }
  TerrainHybridAStarCore global_planner(ha_cfg);

  LeggedMPPIConfig mppi_cfg;
  mppi_cfg.num_samples = 256;
  mppi_cfg.horizon_steps = 18;
  mppi_cfg.nominal_speed_mps = 0.50;
  mppi_cfg.robot_half_width_m = 0.22;
  mppi_cfg.lookahead_dist_m = 0.75;
  mppi_cfg.weight_path_align = 22.0;
  if (baseline == BaselineId::kB3_FullSystem) {
    mppi_cfg.weight_slope_roll = 95.0;
    mppi_cfg.weight_jerk = 6.0;
    mppi_cfg.max_roll_rad = 11.0 * M_PI / 180.0;
    mppi_cfg.ax_max = 0.90;
    mppi_cfg.ay_max = 0.60;
    mppi_cfg.aw_max = 1.40;
  } else {
    mppi_cfg.weight_slope_roll = 0.0;
    mppi_cfg.weight_jerk = 0.15;
    mppi_cfg.max_roll_rad = M_PI_2;
  }
  LeggedMPPICore mppi(mppi_cfg);

  FootstepConfig fs_cfg;
  if (baseline == BaselineId::kB3_FullSystem) {
    fs_cfg.max_accel_x = 0.90;
    fs_cfg.max_accel_y = 0.60;
    fs_cfg.max_accel_w = 1.40;
  }
  FootstepFeasibilityCore footstep_filter(fs_cfg);

  // B1 2D Occupancy map (misses negative obstacles & lacks visibility cleanup)
  TerrainMap b1_map(8.0, 8.0, 0.05);

  RobotState2D state{sc.start.x, sc.start.y, sc.start.yaw, 0.0, 0.0, 0.0};
  double robot_z = terrainHeightGT(sc.terrain, state.x, state.y, nullptr);

  DynamicBox dyn_box;
  dyn_box.x = 0.65;
  dyn_box.y = -1.0;
  const bool has_dyn = (sc.terrain == TerrainId::kDynamicClutter);
  double prev_obs_y = dyn_box.y;
  double est_obs_vy = 0.0;

  const double dt = 0.1;
  const int max_sim_steps = 240;  // 24 seconds simulated
  std::vector<Pose2D> current_path;
  ControlCmd prev_u{};
  ControlCmd prev2_u{};
  std::uint8_t swing_foot = 0;
  int step_tick = 0;

  for (int tick = 0; tick < max_sim_steps; ++tick) {
    if (has_dyn) {
      // Smoothly oscillate box across x = 0.65 at peak 0.35 m/s
      dyn_box.y = 1.0 * std::sin(tick * dt * 0.35);
      if (tick > 0) {
        const double inst_vy = (dyn_box.y - prev_obs_y) / dt;
        est_obs_vy = 0.6 * est_obs_vy + 0.4 * inst_vy;
      }
      prev_obs_y = dyn_box.y;
    }
    const DynamicBox* box_ptr = has_dyn ? &dyn_box : nullptr;

    // 1. Sensor synthesis + M1/M2
    const auto lidar_pts = sampleSyntheticSensors(sc.terrain, state, robot_z, box_ptr, rng, false);
    const auto rgbd_pts = sampleSyntheticSensors(sc.terrain, state, robot_z, box_ptr, rng, true);
    const Eigen::Vector3d origin(state.x, state.y, robot_z + 0.85);
    const Eigen::Vector3d rpos(state.x, state.y, robot_z + 0.70);
    const PoseUncertainty cov{1.0e-4, 1.0e-4, 1.0e-4};

    const auto t_m10 = std::chrono::steady_clock::now();
    TerrainMap* active_base_map = nullptr;
    TerrainMap* active_foot_map = nullptr;

    if (baseline == BaselineId::kB1_Standard2D) {
      b1_map.move(state.x, state.y);
      // Naive 2D occupancy: only marks positive protrusions > robot_z + 0.09 m;
      // negative drops are treated as free space (1.0), and old hits persist (no raycast cleanup).
      for (const auto& pt : lidar_pts) {
        int gx = 0, gy = 0;
        if (!b1_map.worldToGrid(pt.x, pt.y, gx, gy)) continue;
        const bool obstacle = (pt.z > static_cast<float>(robot_z + 0.09));
        float& trav = b1_map.at(b1_map.layerIndex("traversability_base"), gx, gy);
        if (!std::isfinite(trav)) {
          trav = obstacle ? 0.0F : 1.0F;
        } else if (obstacle) {
          trav = 0.0F;  // stale obstacle latches in 2D map without visibility cleanup
        }
        b1_map.at(b1_map.layerIndex("elevation"), gx, gy) = static_cast<float>(robot_z);
        b1_map.at(b1_map.layerIndex("normal_x"), gx, gy) = 0.0F;
        b1_map.at(b1_map.layerIndex("normal_y"), gx, gy) = 0.0F;
        b1_map.at(b1_map.layerIndex("normal_z"), gx, gy) = 1.0F;
      }
      active_base_map = &b1_map;
    } else {
      mapper.integrateLidarCloud(lidar_pts, origin, rpos, cov, dt);
      mapper.integrateRgbdCloud(rgbd_pts, origin, rpos, cov, 0.0);
      analyzer.analyze(mapper.map(), state.x, state.y, 4.5);
      if (mapper.hasNearFieldMap()) {
        analyzer.analyze(mapper.nearFieldMap(), state.x, state.y, 1.5);
        active_foot_map = &mapper.nearFieldMap();
      }
      active_base_map = &mapper.map();
    }
    const auto t_m11 = std::chrono::steady_clock::now();
    metrics.m12_ms.push_back(std::chrono::duration<double, std::milli>(t_m11 - t_m10).count());

    // 2. Global replanning
    const int replan_period = (baseline == BaselineId::kB1_Standard2D) ? 12 : 5;
    if (tick % replan_period == 0 || current_path.empty()) {
      const auto t_g0 = std::chrono::steady_clock::now();
      const auto plan_res = global_planner.plan(
          active_base_map, Pose2D{state.x, state.y, state.yaw}, sc.goal);
      const auto t_g1 = std::chrono::steady_clock::now();
      metrics.m3_global_ms.push_back(
          std::chrono::duration<double, std::milli>(t_g1 - t_g0).count());
      if (plan_res.success) {
        current_path = plan_res.path;
      } else if (current_path.empty()) {
        // Fallback straight-line reference for B1 if 2D costmap blocks stairs
        current_path = {Pose2D{state.x, state.y, state.yaw}, sc.goal};
      }
    }

    // 3. Local control
    ControlCmd cmd_raw{};
    if (baseline == BaselineId::kB1_Standard2D) {
      // Simple DWB-style unicycle tracker along path without terrain critics
      Pose2D tgt = sc.goal;
      for (const auto& p : current_path) {
        if (std::hypot(p.x - state.x, p.y - state.y) >= 0.45) {
          tgt = p;
          break;
        }
      }
      const double ang = TerrainHybridAStarCore::normalizeAngle(
          std::atan2(tgt.y - state.y, tgt.x - state.x) - state.yaw);
      cmd_raw.wz = std::clamp(1.6 * ang, -0.9, 0.9);
      cmd_raw.vx = std::clamp(0.50 * std::max(0.1, std::cos(ang)), 0.0, 0.55);
      cmd_raw.vy = 0.0;
    } else {
      std::vector<nav2_terrain_plugins::DynamicObstacle2D> dyn_obs;
      if (baseline == BaselineId::kB3_FullSystem && has_dyn) {
        dyn_obs.push_back(nav2_terrain_plugins::DynamicObstacle2D{
            dyn_box.x, dyn_box.y, 0.0, est_obs_vy, 0.28});
      }
      const auto t_l0 = std::chrono::steady_clock::now();
      const auto mppi_res = mppi.computeControl(
          active_base_map, current_path, state, sc.seed + tick, dyn_obs);
      const auto t_l1 = std::chrono::steady_clock::now();
      metrics.m3_mppi_ms.push_back(
          std::chrono::duration<double, std::milli>(t_l1 - t_l0).count());
      cmd_raw = mppi_res.command;
    }

    // 4. Module 4: Footstep Feasibility Filter (Convex CBF-QP + Raibert snap)
    ControlCmd cmd_exec = cmd_raw;
    footstep_feasibility::FootstepFilterResult fs_res;
    if (baseline == BaselineId::kB3_FullSystem) {
      const auto t_f0 = std::chrono::steady_clock::now();
      fs_res = footstep_filter.evaluate(
          active_foot_map, active_base_map, state, cmd_raw, swing_foot,
          footstep_feasibility::StanceFootObservation{}, (tick > 0) ? &prev_u : nullptr);
      const auto t_f1 = std::chrono::steady_clock::now();
      metrics.m4_footstep_ms.push_back(
          std::chrono::duration<double, std::milli>(t_f1 - t_f0).count());
      cmd_exec = fs_res.cmd_safe;
      mppi.syncExecutedCommand(cmd_exec);
    } else {
      // Unfiltered nominal Raibert foothold for evaluation
      fs_res = footstep_filter.evaluate(nullptr, nullptr, state, cmd_exec, swing_foot);
    }

    // Jerk tracking
    if (tick >= 2) {
      const double jx = (cmd_exec.vx - 2.0 * prev_u.vx + prev2_u.vx) / (dt * dt);
      const double jy = (cmd_exec.vy - 2.0 * prev_u.vy + prev2_u.vy) / (dt * dt);
      metrics.jerk_sq_sum += (jx * jx + jy * jy);
      ++metrics.jerk_samples;
    }
    prev2_u = prev_u;
    prev_u = cmd_exec;

    // 5. Simulate robot step & evaluate physical safety against ground truth
    const double c = std::cos(state.yaw);
    const double s = std::sin(state.yaw);
    state.x += (c * cmd_exec.vx - s * cmd_exec.vy) * dt;
    state.y += (s * cmd_exec.vx + c * cmd_exec.vy) * dt;
    state.yaw = TerrainHybridAStarCore::normalizeAngle(state.yaw + cmd_exec.wz * dt);
    state.vx = cmd_exec.vx;
    state.vy = cmd_exec.vy;
    state.wz = cmd_exec.wz;

    const double z_gt = terrainHeightGT(sc.terrain, state.x, state.y, box_ptr);
    double nx_gt = 0.0, ny_gt = 0.0, nz_gt = 1.0;
    terrainNormalGT(sc.terrain, state.x, state.y, box_ptr, nx_gt, ny_gt, nz_gt);
    double sp = 0.0, sr = 0.0;
    TerrainHybridAStarCore::computeSlopeRollPitch(state.yaw, nx_gt, ny_gt, sp, sr);
    const double roll_deg = std::abs(std::asin(std::clamp(sr, -1.0, 1.0))) * 180.0 / M_PI;
    const double pitch_deg = std::abs(std::asin(std::clamp(sp, -1.0, 1.0))) * 180.0 / M_PI;
    metrics.max_roll_deg = std::max(metrics.max_roll_deg, roll_deg);
    metrics.max_pitch_deg = std::max(metrics.max_pitch_deg, pitch_deg);

    // Check body fall / collision against ground truth
    if (z_gt < robot_z - 0.24 || (z_gt - robot_z) > 0.26) {
      metrics.fell = true;
      break;
    }
    if (roll_deg > 12.5 && std::hypot(state.vx, state.vy) > 0.15) {
      metrics.fell = true;
      break;
    }
    robot_z = z_gt;

    // Footstep check every 4 ticks (0.4 s step period)
    if (tick % 4 == 0 && !fs_res.steps.empty()) {
      ++step_tick;
      swing_foot = static_cast<std::uint8_t>((swing_foot + 1) % 2);
      ++metrics.total_steps;

      const auto& f = fs_res.steps[0];
      const double z_f = terrainHeightGT(sc.terrain, f.x, f.y, box_ptr);
      // Check sole footprint (half-length 0.05 m) for stair edge straddle
      const double z_f_fwd =
          terrainHeightGT(sc.terrain, f.x + 0.05 * std::cos(f.yaw),
                          f.y + 0.05 * std::sin(f.yaw), box_ptr);
      const double z_f_aft =
          terrainHeightGT(sc.terrain, f.x - 0.05 * std::cos(f.yaw),
                          f.y - 0.05 * std::sin(f.yaw), box_ptr);
      if (std::abs(z_f_fwd - z_f) > 0.06 || std::abs(z_f_aft - z_f) > 0.06 ||
          z_f < robot_z - 0.24) {
        ++metrics.foothold_violations;
      }
    }

    if (std::hypot(sc.goal.x - state.x, sc.goal.y - state.y) <= 0.30) {
      metrics.success = true;
      break;
    }
  }

  return metrics;
}

}  // namespace

int main(int argc, char** argv) {
  std::string out_json = "/ws/benchmarks/results/ablation_results.json";
  if (argc >= 2) {
    out_json = argv[1];
  }

  std::vector<EpisodeScenario> scenarios;
  const int runs_per_terrain = 10;
  for (int r = 0; r < runs_per_terrain; ++r) {
    std::mt19937 g(1000U + static_cast<unsigned int>(r));
    std::uniform_real_distribution<double> jxy(-0.20, 0.20);
    std::uniform_real_distribution<double> jyaw(-0.25, 0.25);

    scenarios.push_back({TerrainId::kSlopesRough, "bench_01_slopes_rough",
                         Pose2D{-1.8 + jxy(g), -0.7 + jxy(g), M_PI_2 + jyaw(g)},
                         Pose2D{2.2 + jxy(g), 0.7 + jxy(g), 0.0}, 100U + r});
    scenarios.push_back({TerrainId::kStairsPlatforms, "bench_02_stairs_platforms",
                         Pose2D{-1.5 + jxy(g) * 0.5, 0.1 + jxy(g) * 0.5, 1.05 + jyaw(g)},
                         Pose2D{1.8 + jxy(g) * 0.5, 0.0, 0.0}, 200U + r});
    scenarios.push_back({TerrainId::kNegativeObstacles, "bench_03_negative_obstacles",
                         Pose2D{-1.3 + jxy(g) * 0.5, 0.0 + jxy(g) * 0.5, jyaw(g)},
                         Pose2D{2.0 + jxy(g) * 0.5, 0.0, 0.0}, 300U + r});
    scenarios.push_back({TerrainId::kDynamicClutter, "bench_04_dynamic_clutter",
                         Pose2D{-1.4 + jxy(g) * 0.5, 0.0 + jxy(g) * 0.5, jyaw(g)},
                         Pose2D{2.0 + jxy(g) * 0.5, 0.0, 0.0}, 400U + r});
  }

  const std::vector<std::pair<BaselineId, std::string>> baselines = {
      {BaselineId::kB1_Standard2D, "B1_Standard_2D_Nav2"},
      {BaselineId::kB2_ElevationNoAnisoNoFootstep, "B2_Elevation_NoAniso_NoFootstep"},
      {BaselineId::kB3_FullSystem, "B3_Full_Terrain_Nav"},
  };

  std::ostringstream json;
  json << "{\n  \"episodes_per_baseline\": " << scenarios.size() << ",\n  \"baselines\": [\n";

  for (std::size_t bi = 0; bi < baselines.size(); ++bi) {
    const auto [bid, bname] = baselines[bi];
    int successes = 0, falls = 0, total_steps = 0, total_fviol = 0;
    double sum_roll = 0.0, sum_pitch = 0.0, jerk_sq = 0.0;
    int jerk_n = 0;
    std::vector<double> m12_all, m3g_all, m3l_all, m4_all;
    std::map<std::string, std::pair<int, int>> per_terrain_ok_fall;

    for (const auto& sc : scenarios) {
      const auto ep = runEpisode(sc, bid);
      if (ep.success) ++successes;
      if (ep.fell) ++falls;
      per_terrain_ok_fall[sc.terrain_name].first += ep.success ? 1 : 0;
      per_terrain_ok_fall[sc.terrain_name].second += ep.fell ? 1 : 0;
      sum_roll += ep.max_roll_deg;
      sum_pitch += ep.max_pitch_deg;
      total_steps += ep.total_steps;
      total_fviol += ep.foothold_violations;
      jerk_sq += ep.jerk_sq_sum;
      jerk_n += ep.jerk_samples;
      m12_all.insert(m12_all.end(), ep.m12_ms.begin(), ep.m12_ms.end());
      m3g_all.insert(m3g_all.end(), ep.m3_global_ms.begin(), ep.m3_global_ms.end());
      m3l_all.insert(m3l_all.end(), ep.m3_mppi_ms.begin(), ep.m3_mppi_ms.end());
      m4_all.insert(m4_all.end(), ep.m4_footstep_ms.begin(), ep.m4_footstep_ms.end());
    }

    const double n_ep = static_cast<double>(scenarios.size());
    const double succ_pct = 100.0 * successes / n_ep;
    const double fall_pct = 100.0 * falls / n_ep;
    const double mean_roll = sum_roll / n_ep;
    const double mean_pitch = sum_pitch / n_ep;
    const double fviol_pct =
        (total_steps > 0) ? (100.0 * total_fviol / static_cast<double>(total_steps)) : 0.0;
    const double jerk_rms = (jerk_n > 0) ? std::sqrt(jerk_sq / static_cast<double>(jerk_n)) : 0.0;

    std::cout << std::fixed << std::setprecision(2)
              << "[" << bname << "] Success=" << succ_pct << "% | Fall=" << fall_pct
              << "% | MaxRoll=" << mean_roll << "deg | FootholdViol=" << fviol_pct
              << "% | JerkRMS=" << jerk_rms
              << " | M12_p95=" << percentile(m12_all, 0.95) << "ms"
              << " | M3G_p95=" << percentile(m3g_all, 0.95) << "ms"
              << " | M3L_p95=" << percentile(m3l_all, 0.95) << "ms"
              << " | M4_p95=" << percentile(m4_all, 0.95) << "ms\n";

    json << "    {\n"
         << "      \"name\": \"" << bname << "\",\n"
         << "      \"success_rate_pct\": " << succ_pct << ",\n"
         << "      \"fall_rate_pct\": " << fall_pct << ",\n"
         << "      \"mean_max_roll_deg\": " << mean_roll << ",\n"
         << "      \"mean_max_pitch_deg\": " << mean_pitch << ",\n"
         << "      \"foothold_violation_pct\": " << fviol_pct << ",\n"
         << "      \"velocity_jerk_rms\": " << jerk_rms << ",\n"
         << "      \"latency_ms\": {\n"
         << "        \"m12_p50\": " << percentile(m12_all, 0.50)
         << ", \"m12_p95\": " << percentile(m12_all, 0.95)
         << ", \"m12_p99\": " << percentile(m12_all, 0.99) << ",\n"
         << "        \"m3_global_p50\": " << percentile(m3g_all, 0.50)
         << ", \"m3_global_p95\": " << percentile(m3g_all, 0.95)
         << ", \"m3_global_p99\": " << percentile(m3g_all, 0.99) << ",\n"
         << "        \"m3_mppi_p50\": " << percentile(m3l_all, 0.50)
         << ", \"m3_mppi_p95\": " << percentile(m3l_all, 0.95)
         << ", \"m3_mppi_p99\": " << percentile(m3l_all, 0.99) << ",\n"
         << "        \"m4_footstep_p50\": " << percentile(m4_all, 0.50)
         << ", \"m4_footstep_p95\": " << percentile(m4_all, 0.95)
         << ", \"m4_footstep_p99\": " << percentile(m4_all, 0.99) << "\n"
         << "      },\n"
         << "      \"per_terrain\": {\n";

    std::size_t ti = 0;
    for (const auto& [tname, ok_fall] : per_terrain_ok_fall) {
      json << "        \"" << tname << "\": {\"successes\": " << ok_fall.first
           << ", \"falls\": " << ok_fall.second << "}";
      if (++ti < per_terrain_ok_fall.size()) json << ",";
      json << "\n";
    }
    json << "      }\n    }" << ((bi + 1 < baselines.size()) ? "," : "") << "\n";
  }
  json << "  ]\n}\n";

  std::ofstream ofs(out_json);
  if (!ofs.is_open()) {
    std::cerr << "Failed to write " << out_json << "\n";
    return 1;
  }
  ofs << json.str();
  std::cout << "Saved ablation results to " << out_json << "\n";
  return 0;
}
