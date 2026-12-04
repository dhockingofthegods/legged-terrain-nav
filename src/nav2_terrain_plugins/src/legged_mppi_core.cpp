#include "nav2_terrain_plugins/legged_mppi_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#ifdef _OPENMP
#include <omp.h>
#endif

namespace nav2_terrain_plugins {

LeggedMPPICore::LeggedMPPICore(const LeggedMPPIConfig& config) : config_(config) {
  allocateBuffers();
}

void LeggedMPPICore::setConfig(const LeggedMPPIConfig& config) {
  config_ = config;
  allocateBuffers();
}

void LeggedMPPICore::allocateBuffers() {
  const std::size_t k = static_cast<std::size_t>(std::max(1, config_.num_samples));
  const std::size_t h = static_cast<std::size_t>(std::max(1, config_.horizon_steps));
  nominal_seq_.assign(h, ControlCmd{});
  sampled_controls_.assign(k * h, ControlCmd{});
  rollout_costs_.assign(k, 0.0);
  rollout_lethal_.assign(k, false);
  weights_.assign(k, 0.0);
  updated_seq_.assign(h, ControlCmd{});
}

void LeggedMPPICore::reset() {
  std::fill(nominal_seq_.begin(), nominal_seq_.end(), ControlCmd{});
  prev_cmd_ = ControlCmd{};
  prev_prev_cmd_ = ControlCmd{};
}

void LeggedMPPICore::setSpeedLimit(double max_speed_mps) {
  active_speed_limit_ = max_speed_mps;
}

void LeggedMPPICore::syncExecutedCommand(const ControlCmd& actual_cmd) {
  const double vx_cap = (active_speed_limit_ > 0.0)
                            ? std::min(config_.vx_max_fwd, active_speed_limit_)
                            : config_.vx_max_fwd;
  ControlCmd clamped;
  clamped.vx = std::clamp(actual_cmd.vx, -config_.vx_max_rev, vx_cap);
  clamped.vy = std::clamp(actual_cmd.vy, -config_.vy_max, config_.vy_max);
  clamped.wz = std::clamp(actual_cmd.wz, -config_.wz_max, config_.wz_max);
  if (!isInsideEllipsoid(clamped, 0.0)) {
    const double vx_lim = (clamped.vx >= 0.0) ? vx_cap : config_.vx_max_rev;
    const double norm = std::sqrt(
        (clamped.vx / std::max(1.0e-4, vx_lim)) * (clamped.vx / std::max(1.0e-4, vx_lim)) +
        (clamped.vy / std::max(1.0e-4, config_.vy_max)) *
            (clamped.vy / std::max(1.0e-4, config_.vy_max)) +
        (clamped.wz / std::max(1.0e-4, config_.wz_max)) *
            (clamped.wz / std::max(1.0e-4, config_.wz_max)));
    if (norm > 1.0) {
      clamped.vx /= norm;
      clamped.vy /= norm;
      clamped.wz /= norm;
    }
  }
  prev_prev_cmd_ = prev_cmd_;
  prev_cmd_ = clamped;
}

bool LeggedMPPICore::isInsideEllipsoid(const ControlCmd& u, double tol) const {
  const double vx_cap = (active_speed_limit_ > 0.0)
                            ? std::min(config_.vx_max_fwd, active_speed_limit_)
                            : config_.vx_max_fwd;
  const double vx_lim = (u.vx >= 0.0) ? vx_cap : config_.vx_max_rev;
  const double r2 = (u.vx / std::max(1.0e-4, vx_lim)) * (u.vx / std::max(1.0e-4, vx_lim)) +
                    (u.vy / std::max(1.0e-4, config_.vy_max)) *
                        (u.vy / std::max(1.0e-4, config_.vy_max)) +
                    (u.wz / std::max(1.0e-4, config_.wz_max)) *
                        (u.wz / std::max(1.0e-4, config_.wz_max));
  return r2 <= 1.0 + tol;
}

ControlCmd LeggedMPPICore::projectConstraints(const ControlCmd& cand, const ControlCmd& prev) const {
  const double dt = config_.dt_sec;
  const double dvx_max = config_.ax_max * dt;
  const double dvy_max = config_.ay_max * dt;
  const double dwz_max = config_.aw_max * dt;

  // Step 1: Clamp acceleration relative to prev
  ControlCmd clamped;
  clamped.vx = std::clamp(cand.vx, prev.vx - dvx_max, prev.vx + dvx_max);
  clamped.vy = std::clamp(cand.vy, prev.vy - dvy_max, prev.vy + dvy_max);
  clamped.wz = std::clamp(cand.wz, prev.wz - dwz_max, prev.wz + dwz_max);

  // Also clamp individual bounds first
  const double vx_cap = (active_speed_limit_ > 0.0)
                            ? std::min(config_.vx_max_fwd, active_speed_limit_)
                            : config_.vx_max_fwd;
  clamped.vx = std::clamp(clamped.vx, -config_.vx_max_rev, vx_cap);
  clamped.vy = std::clamp(clamped.vy, -config_.vy_max, config_.vy_max);
  clamped.wz = std::clamp(clamped.wz, -config_.wz_max, config_.wz_max);

  if (isInsideEllipsoid(clamped, 0.0)) {
    return clamped;
  }

  // Step 2: Line-segment bisection between prev (guaranteed inside ellipsoid) and clamped.
  // Because the ellipsoid is convex and |clamped - prev| <= a_max * dt, any point
  // prev + alpha * (clamped - prev) for alpha in [0, 1] satisfies BOTH constraints.
  ControlCmd safe_prev = prev;
  if (!isInsideEllipsoid(safe_prev, 0.0)) {
    const double vx_lim = (safe_prev.vx >= 0.0) ? vx_cap : config_.vx_max_rev;
    const double norm = std::sqrt(
        (safe_prev.vx / vx_lim) * (safe_prev.vx / vx_lim) +
        (safe_prev.vy / config_.vy_max) * (safe_prev.vy / config_.vy_max) +
        (safe_prev.wz / config_.wz_max) * (safe_prev.wz / config_.wz_max));
    if (norm > 1.0) {
      safe_prev.vx /= norm;
      safe_prev.vy /= norm;
      safe_prev.wz /= norm;
    }
  }

  double lo = 0.0;
  double hi = 1.0;
  for (int it = 0; it < 10; ++it) {
    const double mid = 0.5 * (lo + hi);
    const ControlCmd probe{
        safe_prev.vx + mid * (clamped.vx - safe_prev.vx),
        safe_prev.vy + mid * (clamped.vy - safe_prev.vy),
        safe_prev.wz + mid * (clamped.wz - safe_prev.wz),
    };
    if (isInsideEllipsoid(probe, 0.0)) {
      lo = mid;
    } else {
      hi = mid;
    }
  }
  return ControlCmd{
      safe_prev.vx + lo * (clamped.vx - safe_prev.vx),
      safe_prev.vy + lo * (clamped.vy - safe_prev.vy),
      safe_prev.wz + lo * (clamped.wz - safe_prev.wz),
  };
}

MPPISolveResult LeggedMPPICore::computeControl(
    const terrain_elevation_mapping::TerrainMap* map,
    const std::vector<Pose2D>& global_path,
    const RobotState2D& state,
    unsigned int seed,
    const std::vector<DynamicObstacle2D>& dynamic_obstacles) {
  MPPISolveResult result;
  const int K = std::max(1, config_.num_samples);
  const int H = std::max(1, config_.horizon_steps);
  const double dt = config_.dt_sec;

  // Warm-start shift nominal control sequence
  for (int t = 0; t + 1 < H; ++t) {
    nominal_seq_[static_cast<std::size_t>(t)] = nominal_seq_[static_cast<std::size_t>(t + 1)];
  }
  if (H > 1) {
    nominal_seq_[static_cast<std::size_t>(H - 1)] = nominal_seq_[static_cast<std::size_t>(H - 2)];
  }

  // Find nearest path point & local lookahead target
  std::size_t closest_idx = 0;
  double closest_dist2 = std::numeric_limits<double>::max();
  for (std::size_t i = 0; i < global_path.size(); ++i) {
    const double dx = global_path[i].x - state.x;
    const double dy = global_path[i].y - state.y;
    const double d2 = dx * dx + dy * dy;
    if (d2 < closest_dist2) {
      closest_dist2 = d2;
      closest_idx = i;
    }
  }

  Pose2D local_target{state.x, state.y, state.yaw};
  if (!global_path.empty()) {
    local_target = global_path.back();
    double accum_dist = 0.0;
    for (std::size_t i = closest_idx; i + 1 < global_path.size(); ++i) {
      accum_dist += std::hypot(global_path[i + 1].x - global_path[i].x,
                               global_path[i + 1].y - global_path[i].y);
      if (accum_dist >= config_.lookahead_dist_m) {
        local_target = global_path[i + 1];
        break;
      }
    }
  }

  const bool has_trav = map && map->hasLayer("traversability_base");
  const bool has_norm = map && map->hasLayer("normal_x") && map->hasLayer("normal_y");
  const bool has_var = map && map->hasLayer("variance");
  const bool has_cliff = map && map->hasLayer("cliff_margin");
  const std::size_t idx_trav = has_trav ? map->layerIndex("traversability_base") : 0;
  const std::size_t idx_nx = has_norm ? map->layerIndex("normal_x") : 0;
  const std::size_t idx_ny = has_norm ? map->layerIndex("normal_y") : 0;
  const std::size_t idx_var = has_var ? map->layerIndex("variance") : 0;
  const std::size_t idx_cliff = has_cliff ? map->layerIndex("cliff_margin") : 0;

  const double sin_max_roll = std::sin(config_.max_roll_rad);
  const std::size_t path_end_idx =
      std::min(global_path.size(), closest_idx + static_cast<std::size_t>(35));

#ifdef _OPENMP
  const int n_threads = std::min(4, omp_get_max_threads());
#pragma omp parallel for schedule(static) num_threads(n_threads)
#endif
  for (int k = 0; k < K; ++k) {
    std::mt19937 rng(seed + static_cast<unsigned int>(k) * 7919U);
    std::normal_distribution<double> n01(0.0, 1.0);

    double x = state.x;
    double y = state.y;
    double yaw = state.yaw;
    ControlCmd u_prev = prev_cmd_;
    ControlCmd u_prev2 = prev_prev_cmd_;

    double total_cost = 0.0;
    bool hit_lethal = false;

    for (int t = 0; t < H; ++t) {
      const ControlCmd& u_nom = nominal_seq_[static_cast<std::size_t>(t)];
      ControlCmd cand;
      if (k == 0) {
        // Keep exact nominal trajectory in sample 0
        cand = u_nom;
      } else if (k == 1) {
        // Always include a braking sample for cliff/emergency safety
        cand = ControlCmd{0.0, 0.0, 0.0};
      } else {
        cand.vx = u_nom.vx + config_.noise_vx * n01(rng);
        cand.vy = u_nom.vy + config_.noise_vy * n01(rng);
        cand.wz = u_nom.wz + config_.noise_wz * n01(rng);
      }

      const ControlCmd u = projectConstraints(cand, u_prev);
      sampled_controls_[static_cast<std::size_t>(k * H + t)] = u;

      // Estimate uphill slope-pitch drag at current (x, y) before SE(2) integration
      double uphill_drag = 0.0;
      if (has_norm && map && map->isInside(x, y)) {
        int ngx = 0, ngy = 0;
        if (map->worldToGrid(x, y, ngx, ngy)) {
          const float nx_c = map->at(idx_nx, ngx, ngy);
          const float ny_c = map->at(idx_ny, ngx, ngy);
          if (std::isfinite(nx_c) && std::isfinite(ny_c)) {
            double sin_pitch_cur = 0.0, sin_roll_cur = 0.0;
            TerrainHybridAStarCore::computeSlopeRollPitch(yaw, nx_c, ny_c, sin_pitch_cur,
                                                          sin_roll_cur);
            if (sin_pitch_cur > 0.05) {
              uphill_drag = 1.30 * sin_pitch_cur;
            }
          }
        }
      }
      const double eff_vx =
          (u.vx > 0.0 && uphill_drag > 0.0) ? std::max(0.0, u.vx - uphill_drag) : u.vx;

      // Forward Euler SE(2) integration
      const double c = std::cos(yaw);
      const double s = std::sin(yaw);
      x += (c * eff_vx - s * u.vy) * dt;
      y += (s * eff_vx + c * u.vy) * dt;
      yaw = TerrainHybridAStarCore::normalizeAngle(yaw + u.wz * dt);

      // Jerk penalty
      const double jx = u.vx - 2.0 * u_prev.vx + u_prev2.vx;
      const double jy = u.vy - 2.0 * u_prev.vy + u_prev2.vy;
      const double jw = u.wz - 2.0 * u_prev.wz + u_prev2.wz;
      total_cost += config_.weight_jerk * (jx * jx + jy * jy + 0.5 * jw * jw) * dt;
      total_cost += config_.weight_sidestep * (u.vy * u.vy) * dt;

      // Path alignment cost (nearest point in local path slice)
      if (!global_path.empty()) {
        double best_d2 = std::numeric_limits<double>::max();
        double ref_yaw = yaw;
        for (std::size_t pi = closest_idx; pi < path_end_idx; ++pi) {
          const double pdx = global_path[pi].x - x;
          const double pdy = global_path[pi].y - y;
          const double d2 = pdx * pdx + pdy * pdy;
          if (d2 < best_d2) {
            best_d2 = d2;
            ref_yaw = global_path[pi].yaw;
          }
        }
        const double dyaw = TerrainHybridAStarCore::normalizeAngle(ref_yaw - yaw);
        total_cost += (config_.weight_path_align * best_d2 +
                       config_.weight_heading_align * dyaw * dyaw) *
                      dt;
      }

      // Terrain critics (traversability, cliff, roll, variance-modulated speed)
      double local_trav = 0.7;
      double local_var = 0.005;
      if (map && map->isInside(x, y)) {
        bool lethal_cell = false;
        int cgx = 0, cgy = 0;
        if (map->worldToGrid(x, y, cgx, cgy)) {
          if (has_trav) {
            const float tv = map->at(idx_trav, cgx, cgy);
            if (std::isfinite(tv)) {
              if (tv <= static_cast<float>(config_.lethal_traversability_thresh)) {
                lethal_cell = true;
              }
              local_trav = std::clamp(static_cast<double>(tv), 0.0, 1.0);
            } else {
              total_cost += config_.weight_unknown * dt;
            }
          }
          if (has_cliff) {
            const float cm = map->at(idx_cliff, cgx, cgy);
            if (std::isfinite(cm) && cm >= 0.95F) {
              lethal_cell = true;
            }
          }
          if (has_norm) {
            const float nx = map->at(idx_nx, cgx, cgy);
            const float ny = map->at(idx_ny, cgx, cgy);
            if (std::isfinite(nx) && std::isfinite(ny)) {
              double sin_pitch = 0.0, sin_roll = 0.0;
              TerrainHybridAStarCore::computeSlopeRollPitch(yaw, nx, ny, sin_pitch, sin_roll);
              total_cost += config_.weight_slope_roll * (sin_roll * sin_roll) * dt;
              if (std::abs(sin_roll) > sin_max_roll) {
                total_cost += 0.25 * config_.weight_lethal * dt;
              }
            }
          }
          if (has_var) {
            const float v = map->at(idx_var, cgx, cgy);
            if (std::isfinite(v)) {
              local_var = std::max(0.0, static_cast<double>(v));
            }
          }
        }

        // Check lateral shoulders, front-paw corners, and front center nose against lethal cells/cliffs
        const double sh_x = -std::sin(yaw) * config_.robot_half_width_m;
        const double sh_y = std::cos(yaw) * config_.robot_half_width_m;
        const double fw_x = std::cos(yaw) * 0.32;
        const double fw_y = std::sin(yaw) * 0.32;
        const double sh_pts[5][2] = {
            {x + sh_x, y + sh_y},
            {x - sh_x, y - sh_y},
            {x + fw_x + sh_x, y + fw_y + sh_y},
            {x + fw_x - sh_x, y + fw_y - sh_y},
            {x + fw_x, y + fw_y},
        };
        for (int ci = 0; ci < 5; ++ci) {
          int sgx = 0, sgy = 0;
          if (!map->worldToGrid(sh_pts[ci][0], sh_pts[ci][1], sgx, sgy)) continue;
          if (has_trav) {
            const float tv = map->at(idx_trav, sgx, sgy);
            if (std::isfinite(tv)) {
              if (tv <= static_cast<float>(config_.lethal_traversability_thresh)) {
                lethal_cell = true;
              }
              if (ci < 2) {
                local_trav = std::min(local_trav, std::clamp(static_cast<double>(tv), 0.0, 1.0));
              }
            }
          }
          if (has_cliff) {
            const float cm = map->at(idx_cliff, sgx, sgy);
            if (std::isfinite(cm) && cm >= 0.95F) lethal_cell = true;
          }
        }

        if (lethal_cell) {
          hit_lethal = true;
          const double speed2 = u.vx * u.vx + u.vy * u.vy;
          total_cost += config_.weight_lethal * (1.0 + 4.0 * speed2) * dt;
        } else {
          total_cost += config_.weight_traversability * (1.0 - local_trav) * (1.0 - local_trav) * dt;
        }
      }

      // Terrain & uncertainty speed modulation critic
      const double goal_dist =
          global_path.empty() ? 10.0 : std::hypot(global_path.back().x - x, global_path.back().y - y);
      const double goal_scale = std::clamp(goal_dist / 0.6, 0.0, 1.0);
      const double v_ref = config_.nominal_speed_mps * goal_scale *
                               std::max(config_.min_terrain_speed_scale, local_trav) *
                               std::exp(-config_.variance_speed_decay * local_var) +
                           uphill_drag;
      const double v_mag = std::hypot(u.vx, u.vy);
      if (v_mag > v_ref) {
        total_cost += config_.weight_speed_mod * (v_mag - v_ref) * (v_mag - v_ref) * dt;
      }

      // Running progress toward local lookahead target (prevents slow uphill creep)
      const double run_dx = local_target.x - x;
      const double run_dy = local_target.y - y;
      total_cost += 0.10 * config_.weight_goal * (run_dx * run_dx + run_dy * run_dy) * dt;

      // Predictive dynamic obstacle avoidance along rollout horizon (center + nose + tail)
      if (!dynamic_obstacles.empty()) {
        const double tau = static_cast<double>(t + 1) * dt;
        const double c_y = std::cos(yaw);
        const double s_y = std::sin(yaw);
        for (const auto& obs : dynamic_obstacles) {
          const double ox = obs.x + obs.vx * tau;
          const double oy = obs.y + obs.vy * tau;
          const double d_center = std::hypot(x - ox, y - oy);
          const double d_nose = std::hypot((x + 0.34 * c_y) - ox, (y + 0.34 * s_y) - oy);
          const double d_tail = std::hypot((x - 0.22 * c_y) - ox, (y - 0.22 * s_y) - oy);
          const double dist = std::min({d_center, d_nose, d_tail});
          const double hard_r = obs.radius + config_.robot_half_width_m + 0.05;
          const double soft_r = hard_r + 0.22;
          if (dist < hard_r) {
            hit_lethal = true;
            const double speed2 = u.vx * u.vx + u.vy * u.vy;
            total_cost += config_.weight_lethal * (1.0 + 4.0 * speed2) * dt;
          } else if (dist < soft_r) {
            const double pen = (soft_r - dist) / 0.22;
            total_cost += config_.weight_traversability * 4.5 * (pen * pen) * dt;
          }
        }
      }

      u_prev2 = u_prev;
      u_prev = u;
    }

    // Terminal goal critic
    const double term_dx = local_target.x - x;
    const double term_dy = local_target.y - y;
    total_cost += config_.weight_goal * (term_dx * term_dx + term_dy * term_dy);

    rollout_costs_[static_cast<std::size_t>(k)] = total_cost;
    rollout_lethal_[static_cast<std::size_t>(k)] = hit_lethal;
  }

  // Softmax importance weighting
  double min_cost = std::numeric_limits<double>::max();
  int best_k = 0;
  bool any_safe = false;
  for (int k = 0; k < K; ++k) {
    if (!rollout_lethal_[static_cast<std::size_t>(k)]) {
      any_safe = true;
    }
    if (rollout_costs_[static_cast<std::size_t>(k)] < min_cost) {
      min_cost = rollout_costs_[static_cast<std::size_t>(k)];
      best_k = k;
    }
  }
  result.min_cost = min_cost;
  result.emergency_stop_recommended = !any_safe;

  const double inv_lambda = 1.0 / std::max(1.0e-3, config_.temperature);
  double weight_sum = 0.0;
  for (int k = 0; k < K; ++k) {
    const double w =
        std::exp(-std::min(50.0, (rollout_costs_[static_cast<std::size_t>(k)] - min_cost) * inv_lambda));
    weights_[static_cast<std::size_t>(k)] = w;
    weight_sum += w;
  }

  std::fill(updated_seq_.begin(), updated_seq_.end(), ControlCmd{});
  if (weight_sum > 1.0e-12) {
    for (int t = 0; t < H; ++t) {
      double svx = 0.0, svy = 0.0, swz = 0.0;
      for (int k = 0; k < K; ++k) {
        const double w = weights_[static_cast<std::size_t>(k)];
        const auto& u = sampled_controls_[static_cast<std::size_t>(k * H + t)];
        svx += w * u.vx;
        svy += w * u.vy;
        swz += w * u.wz;
      }
      updated_seq_[static_cast<std::size_t>(t)] =
          ControlCmd{svx / weight_sum, svy / weight_sum, swz / weight_sum};
    }
  } else {
    for (int t = 0; t < H; ++t) {
      updated_seq_[static_cast<std::size_t>(t)] =
          sampled_controls_[static_cast<std::size_t>(best_k * H + t)];
    }
  }

  // Temporal 3-tap smoothing + strict constraint projection
  ControlCmd u_prev = prev_cmd_;
  for (int t = 0; t < H; ++t) {
    ControlCmd smoothed = updated_seq_[static_cast<std::size_t>(t)];
    if (t > 0 && t + 1 < H) {
      const auto& um = updated_seq_[static_cast<std::size_t>(t - 1)];
      const auto& up = updated_seq_[static_cast<std::size_t>(t + 1)];
      smoothed.vx = 0.2 * um.vx + 0.6 * smoothed.vx + 0.2 * up.vx;
      smoothed.vy = 0.2 * um.vy + 0.6 * smoothed.vy + 0.2 * up.vy;
      smoothed.wz = 0.2 * um.wz + 0.6 * smoothed.wz + 0.2 * up.wz;
    }
    nominal_seq_[static_cast<std::size_t>(t)] = projectConstraints(smoothed, u_prev);
    u_prev = nominal_seq_[static_cast<std::size_t>(t)];
  }

  result.command = nominal_seq_[0];
  prev_prev_cmd_ = prev_cmd_;
  prev_cmd_ = result.command;

  // Build optimal trajectory for visualization
  result.optimal_trajectory.reserve(static_cast<std::size_t>(H + 1));
  double ox = state.x, oy = state.y, oyaw = state.yaw;
  result.optimal_trajectory.push_back(Pose2D{ox, oy, oyaw});
  for (int t = 0; t < H; ++t) {
    const auto& u = nominal_seq_[static_cast<std::size_t>(t)];
    const double c = std::cos(oyaw);
    const double s = std::sin(oyaw);
    ox += (c * u.vx - s * u.vy) * dt;
    oy += (s * u.vx + c * u.vy) * dt;
    oyaw = TerrainHybridAStarCore::normalizeAngle(oyaw + u.wz * dt);
    result.optimal_trajectory.push_back(Pose2D{ox, oy, oyaw});
  }

  // Export up to 16 sampled trajectories for RViz2 visualization
  const int vis_count = std::min(K, 16);
  const int vis_stride = std::max(1, K / vis_count);
  for (int k = 0; k < K && static_cast<int>(result.sample_trajectories.size()) < vis_count;
       k += vis_stride) {
    std::vector<Pose2D> traj;
    traj.reserve(static_cast<std::size_t>(H + 1));
    double sx = state.x, sy = state.y, syaw = state.yaw;
    traj.push_back(Pose2D{sx, sy, syaw});
    for (int t = 0; t < H; ++t) {
      const auto& u = sampled_controls_[static_cast<std::size_t>(k * H + t)];
      const double c = std::cos(syaw);
      const double s = std::sin(syaw);
      sx += (c * u.vx - s * u.vy) * dt;
      sy += (s * u.vx + c * u.vy) * dt;
      syaw = TerrainHybridAStarCore::normalizeAngle(syaw + u.wz * dt);
      traj.push_back(Pose2D{sx, sy, syaw});
    }
    result.sample_trajectories.push_back(std::move(traj));
  }

  return result;
}

}  // namespace nav2_terrain_plugins
