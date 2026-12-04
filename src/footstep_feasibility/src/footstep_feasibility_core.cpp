#include "footstep_feasibility/footstep_feasibility_core.hpp"

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <limits>

namespace footstep_feasibility {

FootstepFeasibilityCore::FootstepFeasibilityCore(const FootstepConfig& config) : config_(config) {}

void FootstepFeasibilityCore::sampleTerrainAt(
    const terrain_elevation_mapping::TerrainMap* primary_map,
    const terrain_elevation_mapping::TerrainMap* fallback_map,
    double wx, double wy,
    float& score_out, float& elev_out, float& step_out) const {
  const auto* m =
      (primary_map && primary_map->isInside(wx, wy)) ? primary_map : fallback_map;
  if (!m || !m->isInside(wx, wy)) {
    score_out = 0.75F;
    elev_out = 0.0F;
    step_out = 0.0F;
    return;
  }

  float score = m->hasLayer("foothold_score")
                    ? m->sampleNearestWorld("foothold_score", wx, wy)
                    : m->sampleNearestWorld("traversability_base", wx, wy);
  if (!std::isfinite(score) && fallback_map && m != fallback_map && fallback_map->isInside(wx, wy)) {
    score = fallback_map->hasLayer("foothold_score")
                ? fallback_map->sampleNearestWorld("foothold_score", wx, wy)
                : fallback_map->sampleNearestWorld("traversability_base", wx, wy);
  }

  float elev = m->hasLayer("elevation") ? m->sampleNearestWorld("elevation", wx, wy) : 0.0F;
  if (!std::isfinite(elev)) {
    elev = 0.0F;
  }
  float step = m->hasLayer("step_height") ? m->sampleNearestWorld("step_height", wx, wy) : 0.0F;
  if (!std::isfinite(step)) {
    step = 0.0F;
  }

  // Observed lethal obstacles/cliffs have finite score=0.0 and remain rejected;
  // unobserved NaN cells inside the immediate sensor blind spot get a safe unknown fallback.
  score_out = std::isfinite(score) ? std::clamp(score, 0.0F, 1.0F) : 0.55F;
  elev_out = elev;
  step_out = step;
}

FootstepTarget FootstepFeasibilityCore::projectAndSnapStep(
    const terrain_elevation_mapping::TerrainMap* primary_map,
    const terrain_elevation_mapping::TerrainMap* fallback_map,
    double base_x, double base_y, double base_yaw,
    double vx_est_body, double vy_est_body,
    const nav2_terrain_plugins::ControlCmd& cmd,
    std::uint8_t foot_id,
    double other_foot_x, double other_foot_y,
    double hip_x_offset_m,
    double hip_y_offset_m,
    bool override_hip_y) const {
  FootstepTarget target;
  target.foot_id = foot_id;
  const double side_sign = (foot_id % 2 == 0) ? 1.0 : -1.0;  // +y left, -y right
  const double hy = override_hip_y ? hip_y_offset_m : (side_sign * config_.hip_half_width_m);
  const double hx = hip_x_offset_m;

  const double c = std::cos(base_yaw);
  const double s = std::sin(base_yaw);

  // Hip origin in world frame
  const double hip_x = base_x + c * hx - s * hy;
  const double hip_y = base_y + s * hx + c * hy;

  // Raibert / Capture-Point nominal displacement in body frame
  const double half_T = 0.5 * config_.step_period_sec;
  const double local_dx = half_T * cmd.vx + config_.capture_gain_kv * (vx_est_body - cmd.vx);
  const double local_dy = half_T * cmd.vy + config_.capture_gain_kv * (vy_est_body - cmd.vy);

  const double nom_x = hip_x + c * local_dx - s * local_dy;
  const double nom_y = hip_y + s * local_dx + c * local_dy;

  const double r_snap = config_.snap_radius_m;
  const double step_m = std::max(0.015, config_.snap_grid_step_m);
  const double r_snap2 = r_snap * r_snap;
  const double max_reach2 = config_.max_reach_m * config_.max_reach_m;
  const double min_inter2 = config_.min_interfoot_dist_m * config_.min_interfoot_dist_m;

  // First evaluate nominal foothold directly
  float nom_score = 0.0F, nom_elev = 0.0F, nom_step = 0.0F;
  sampleTerrainAt(primary_map, fallback_map, nom_x, nom_y, nom_score, nom_elev, nom_step);

  const double nom_reach2 = (nom_x - hip_x) * (nom_x - hip_x) + (nom_y - hip_y) * (nom_y - hip_y);
  const double nom_inter2 =
      (nom_x - other_foot_x) * (nom_x - other_foot_x) + (nom_y - other_foot_y) * (nom_y - other_foot_y);
  const bool nom_kin_ok = (nom_reach2 <= max_reach2) && (nom_inter2 >= min_inter2);

  // Accept nominal Raibert foothold directly when already kinematically valid and safe
  if (nom_kin_ok && static_cast<double>(nom_score) >= config_.snap_trigger_score) {
    target.x = nom_x;
    target.y = nom_y;
    target.z = nom_elev;
    target.yaw = base_yaw + half_T * cmd.wz;
    target.foothold_score = nom_score;
    target.step_height = nom_step;
    target.is_snapped = false;
    target.is_feasible = true;
    return target;
  }

  double best_obj = -std::numeric_limits<double>::max();
  bool found = false;
  double best_x = nom_x;
  double best_y = nom_y;
  float best_score = nom_score;
  float best_elev = nom_elev;
  float best_step = nom_step;

  for (double dy = -r_snap; dy <= r_snap + 1.0e-6; dy += step_m) {
    for (double dx = -r_snap; dx <= r_snap + 1.0e-6; dx += step_m) {
      const double d2 = dx * dx + dy * dy;
      if (d2 > r_snap2) {
        continue;
      }
      const double cx = nom_x + dx;
      const double cy = nom_y + dy;

      const double reach2 = (cx - hip_x) * (cx - hip_x) + (cy - hip_y) * (cy - hip_y);
      if (reach2 > max_reach2) {
        continue;
      }
      const double inter2 =
          (cx - other_foot_x) * (cx - other_foot_x) + (cy - other_foot_y) * (cy - other_foot_y);
      if (inter2 < min_inter2) {
        continue;
      }

      float sc = 0.0F, el = 0.0F, st = 0.0F;
      sampleTerrainAt(primary_map, fallback_map, cx, cy, sc, el, st);
      if (static_cast<double>(sc) < config_.min_foothold_score) {
        continue;
      }

      const double obj =
          config_.weight_foothold_score * static_cast<double>(sc) - config_.weight_snap_dist * d2;
      if (obj > best_obj) {
        best_obj = obj;
        best_x = cx;
        best_y = cy;
        best_score = sc;
        best_elev = el;
        best_step = st;
        found = true;
      }
    }
  }

  if (found) {
    target.x = best_x;
    target.y = best_y;
    target.z = best_elev;
    target.yaw = base_yaw + half_T * cmd.wz;
    target.foothold_score = best_score;
    target.step_height = best_step;
    target.is_snapped = std::hypot(best_x - nom_x, best_y - nom_y) > 0.01;
    target.is_feasible = true;
  } else {
    target.x = nom_x;
    target.y = nom_y;
    target.z = nom_elev;
    target.yaw = base_yaw + half_T * cmd.wz;
    target.foothold_score = nom_kin_ok ? nom_score : 0.0F;
    target.step_height = nom_step;
    target.is_snapped = false;
    target.is_feasible = false;
  }

  return target;
}

void FootstepFeasibilityCore::collectCbfConstraints(
    const terrain_elevation_mapping::TerrainMap* foothold_map,
    const terrain_elevation_mapping::TerrainMap* base_map,
    double hip_x, double hip_y, double base_yaw,
    double ref_foot_x, double ref_foot_y,
    std::vector<LinearConstraint>& constraints) const {
  const auto* m =
      (base_map && base_map->isInside(ref_foot_x, ref_foot_y)) ? base_map : foothold_map;
  if (!m) {
    return;
  }

  const bool has_trav = m->hasLayer("traversability_base");
  const bool has_cliff = m->hasLayer("cliff_margin");
  if (!has_trav && !has_cliff) {
    return;
  }

  const double res = std::max(0.02, m->resolution());
  const double scan_r = config_.cbf_obstacle_scan_radius_m;
  const double scan_r2 = scan_r * scan_r;
  const double r_safe = config_.cbf_safety_margin_m + 0.5 * res;
  const double step_gain = std::max(0.10, 0.5 * config_.step_period_sec);
  const double c = std::cos(base_yaw);
  const double s = std::sin(base_yaw);

  // Sample grid around predicted foothold for lethal/cliff cells and build linearized CBF planes
  int gx0 = 0, gy0 = 0;
  int gx1 = 0, gy1 = 0;
  if (!m->worldToGrid(ref_foot_x - scan_r, ref_foot_y - scan_r, gx0, gy0)) {
    gx0 = std::max(0, gx0);
    gy0 = std::max(0, gy0);
  }
  if (!m->worldToGrid(ref_foot_x + scan_r, ref_foot_y + scan_r, gx1, gy1)) {
    gx1 = std::min(m->sizeX() - 1, gx1);
    gy1 = std::min(m->sizeY() - 1, gy1);
  }

  const std::size_t idx_trav = has_trav ? m->layerIndex("traversability_base") : 0;
  const std::size_t idx_cliff = has_cliff ? m->layerIndex("cliff_margin") : 0;
  const bool has_step = m->hasLayer("step_height");
  const std::size_t idx_step = has_step ? m->layerIndex("step_height") : 0;

  // Keep up to the 6 closest distinct directional hazards to keep QP ultra-fast
  struct Hazard {
    double dist2;
    double wx;
    double wy;
  };
  std::vector<Hazard> hazards;
  hazards.reserve(32);

  for (int gy = gy0; gy <= gy1; ++gy) {
    for (int gx = gx0; gx <= gx1; ++gx) {
      bool is_hazard = false;
      if (has_cliff) {
        const float cm = m->at(idx_cliff, gx, gy);
        if (std::isfinite(cm) && cm >= 0.90F) {
          is_hazard = true;
        }
      }
      if (!is_hazard && has_trav) {
        const float tv = m->at(idx_trav, gx, gy);
        const float sh = has_step ? m->at(idx_step, gx, gy) : 1.0F;
        const bool non_stair_lethal = !std::isfinite(sh) || sh > 0.22F;
        if (std::isfinite(tv) && tv <= 0.03F && non_stair_lethal) {
          is_hazard = true;
        }
      }
      if (!is_hazard) {
        continue;
      }

      double wx = 0.0, wy = 0.0;
      m->gridToWorld(gx, gy, wx, wy);
      const double d2 = (wx - ref_foot_x) * (wx - ref_foot_x) +
                        (wy - ref_foot_y) * (wy - ref_foot_y);
      if (d2 <= scan_r2) {
        hazards.push_back(Hazard{d2, wx, wy});
      }
    }
  }

  if (hazards.empty()) {
    return;
  }
  std::sort(hazards.begin(), hazards.end(),
            [](const Hazard& a, const Hazard& b) { return a.dist2 < b.dist2; });

  const std::size_t max_keep = std::min<std::size_t>(6, hazards.size());
  for (std::size_t i = 0; i < max_keep; ++i) {
    const double ox = hazards[i].wx;
    const double oy = hazards[i].wy;
    // Outward normal from obstacle toward hip (safe interior side)
    double nx_w = hip_x - ox;
    double ny_w = hip_y - oy;
    double n_norm = std::hypot(nx_w, ny_w);
    if (n_norm < 1.0e-4) {
      nx_w = -c;
      ny_w = -s;
      n_norm = 1.0;
    }
    nx_w /= n_norm;
    ny_w /= n_norm;

    // Rotate normal into robot body frame: n_b = R^T * n_w
    const double nx_b = c * nx_w + s * ny_w;
    const double ny_b = -s * nx_w + c * ny_w;

    // Barrier h(u) = n_w^T * (p_hip + step_gain * R * u_xy - p_obs) - r_safe >= 0
    // => (-step_gain * nx_b) * vx + (-step_gain * ny_b) * vy <= n_w^T*(p_hip - p_obs) - r_safe
    const double h_hip = nx_w * (hip_x - ox) + ny_w * (hip_y - oy) - r_safe;
    const double rhs =
        (h_hip >= 0.0) ? h_hip : std::max(-step_gain * config_.vx_max_rev, h_hip * config_.cbf_alpha * 0.25);

    constraints.push_back(LinearConstraint{-step_gain * nx_b, -step_gain * ny_b, 0.0, rhs});
  }
}

nav2_terrain_plugins::ControlCmd FootstepFeasibilityCore::projectBoxAndEllipsoid(
    const nav2_terrain_plugins::ControlCmd& cand,
    const nav2_terrain_plugins::ControlCmd& cmd_prev,
    bool enforce_accel_bounds) const {
  nav2_terrain_plugins::ControlCmd out = cand;

  if (enforce_accel_bounds) {
    const double dvx = config_.max_accel_x * config_.filter_dt_sec;
    const double dvy = config_.max_accel_y * config_.filter_dt_sec;
    const double dwz = config_.max_accel_w * config_.filter_dt_sec;
    out.vx = std::clamp(out.vx, cmd_prev.vx - dvx, cmd_prev.vx + dvx);
    out.vy = std::clamp(out.vy, cmd_prev.vy - dvy, cmd_prev.vy + dvy);
    out.wz = std::clamp(out.wz, cmd_prev.wz - dwz, cmd_prev.wz + dwz);
  }

  out.vx = std::clamp(out.vx, -config_.vx_max_rev, config_.vx_max_fwd);
  out.vy = std::clamp(out.vy, -config_.vy_max, config_.vy_max);
  out.wz = std::clamp(out.wz, -config_.wz_max, config_.wz_max);

  const double vx_lim = (out.vx >= 0.0) ? config_.vx_max_fwd : config_.vx_max_rev;
  const double r2 = (out.vx / std::max(1.0e-4, vx_lim)) * (out.vx / std::max(1.0e-4, vx_lim)) +
                    (out.vy / std::max(1.0e-4, config_.vy_max)) *
                        (out.vy / std::max(1.0e-4, config_.vy_max)) +
                    (out.wz / std::max(1.0e-4, config_.wz_max)) *
                        (out.wz / std::max(1.0e-4, config_.wz_max));
  if (r2 > 1.0) {
    const double inv = 1.0 / std::sqrt(r2);
    out.vx *= inv;
    out.vy *= inv;
    out.wz *= inv;
  }
  return out;
}

nav2_terrain_plugins::ControlCmd FootstepFeasibilityCore::solveCbfQp(
    const nav2_terrain_plugins::ControlCmd& cmd_nom,
    const nav2_terrain_plugins::ControlCmd& cmd_prev,
    bool enforce_accel_bounds,
    const std::vector<LinearConstraint>& constraints,
    bool& cbf_triggered) const {
  cbf_triggered = false;
  if (constraints.empty()) {
    return projectBoxAndEllipsoid(cmd_nom, cmd_prev, enforce_accel_bounds);
  }

  // Weighted metric W = diag(1.0, 1.5, 0.4) -> W^{-1} = diag(1.0, 2/3, 2.5)
  const Eigen::Vector3d w_diag(1.0, 1.5, 0.4);
  const Eigen::Vector3d w_inv(1.0, 1.0 / 1.5, 1.0 / 0.4);
  const Eigen::Vector3d u_nom(cmd_nom.vx, cmd_nom.vy, cmd_nom.wz);

  // Check if nominal command already satisfies all linear CBF half-spaces
  bool any_violated = false;
  for (const auto& con : constraints) {
    const double lhs = con.ax * u_nom.x() + con.ay * u_nom.y() + con.az * u_nom.z();
    if (lhs > con.b + 1.0e-5) {
      any_violated = true;
      break;
    }
  }
  if (!any_violated) {
    return projectBoxAndEllipsoid(cmd_nom, cmd_prev, enforce_accel_bounds);
  }

  cbf_triggered = true;
  // Dykstra's alternating projection in W-weighted Euclidean space (zero heap allocations)
  Eigen::Vector3d x = u_nom;
  const std::size_t m_lin = constraints.size();
  std::array<Eigen::Vector3d, 16> p_lin{};
  const std::size_t used_lin = std::min<std::size_t>(m_lin, p_lin.size());
  Eigen::Vector3d p_box = Eigen::Vector3d::Zero();

  for (int iter = 0; iter < 15; ++iter) {
    // 1. Project onto each linear CBF half-space a_i^T u <= b_i in W-metric
    for (std::size_t i = 0; i < used_lin; ++i) {
      const auto& con = constraints[i];
      const Eigen::Vector3d a(con.ax, con.ay, con.az);
      const double denom = a.dot(w_inv.cwiseProduct(a));
      if (denom < 1.0e-12) {
        continue;
      }
      const Eigen::Vector3d y = x + p_lin[i];
      const double viol = a.dot(y) - con.b;
      Eigen::Vector3d x_new = y;
      if (viol > 0.0) {
        x_new = y - (viol / denom) * w_inv.cwiseProduct(a);
      }
      p_lin[i] = y - x_new;
      x = x_new;
    }

    // 2. Project onto acceleration box + ellipsoid convex set
    const Eigen::Vector3d y_box = x + p_box;
    const auto proj = projectBoxAndEllipsoid(
        nav2_terrain_plugins::ControlCmd{y_box.x(), y_box.y(), y_box.z()},
        cmd_prev, enforce_accel_bounds);
    const Eigen::Vector3d x_box(proj.vx, proj.vy, proj.wz);
    p_box = y_box - x_box;
    x = x_box;
  }

  // Final strict feasibility guarantee onto convex box + ellipsoid
  (void)w_diag;
  return projectBoxAndEllipsoid(
      nav2_terrain_plugins::ControlCmd{x.x(), x.y(), x.z()},
      cmd_prev, enforce_accel_bounds);
}

FootstepFilterResult FootstepFeasibilityCore::evaluate(
    const terrain_elevation_mapping::TerrainMap* foothold_map,
    const terrain_elevation_mapping::TerrainMap* base_map,
    const nav2_terrain_plugins::RobotState2D& state,
    const nav2_terrain_plugins::ControlCmd& cmd_raw,
    std::uint8_t next_swing_foot,
    const StanceFootObservation& stance_obs,
    const nav2_terrain_plugins::ControlCmd* prev_safe_cmd) const {
  FootstepFilterResult res;
  res.cmd_safe = cmd_raw;

  const double c = std::cos(state.yaw);
  const double s = std::sin(state.yaw);
  const nav2_terrain_plugins::ControlCmd accel_ref =
      prev_safe_cmd ? *prev_safe_cmd : nav2_terrain_plugins::ControlCmd{state.vx, state.vy, state.wz};
  const bool enforce_accel = (prev_safe_cmd != nullptr);

  // Build swing foot list depending on gait mode (biped 2-foot vs quadruped 4-foot diagonal trot)
  struct SwingSpec {
    std::uint8_t foot_id;
    double hx;
    double hy;
    double other_x;
    double other_y;
  };
  std::vector<SwingSpec> swing_specs;

  if (config_.gait_mode == RobotGaitMode::kQuadruped4Foot) {
    // Diagonal trot pair: pair 0 = FL(0)+RR(3), pair 1 = FR(1)+RL(2)
    const bool pair_a = (next_swing_foot % 2 == 0);
    const std::uint8_t f_front = pair_a ? 0 : 1;
    const std::uint8_t f_hind = pair_a ? 3 : 2;
    const double y_front = pair_a ? config_.hip_half_width_m : -config_.hip_half_width_m;
    const double y_hind = pair_a ? -config_.hip_half_width_m : config_.hip_half_width_m;

    // Stance diagonal pair provides opposite-side clearance reference
    const double st_front_x = state.x + c * config_.hip_half_length_m - s * (-y_front);
    const double st_front_y = state.y + s * config_.hip_half_length_m + c * (-y_front);
    const double st_hind_x = state.x + c * (-config_.hip_half_length_m) - s * (-y_hind);
    const double st_hind_y = state.y + s * (-config_.hip_half_length_m) + c * (-y_hind);

    swing_specs.push_back({f_front, config_.hip_half_length_m, y_front, st_front_x, st_front_y});
    swing_specs.push_back({f_hind, -config_.hip_half_length_m, y_hind, st_hind_x, st_hind_y});
  } else {
    const std::uint8_t foot1 = next_swing_foot % 2;
    const double side_sign = (foot1 == 0) ? 1.0 : -1.0;
    const double stance_side = -side_sign;
    double stance_x = state.x - s * (stance_side * config_.hip_half_width_m);
    double stance_y = state.y + c * (stance_side * config_.hip_half_width_m);
    if (stance_obs.valid) {
      stance_x = stance_obs.x;
      stance_y = stance_obs.y;
    }
    swing_specs.push_back({foot1, 0.0, side_sign * config_.hip_half_width_m, stance_x, stance_y});
  }

  // Step 1: Collect CBF-QP half-space constraints across active swing feet
  nav2_terrain_plugins::ControlCmd cmd_qp = cmd_raw;
  if (config_.enable_cbf_qp && (base_map || foothold_map)) {
    std::vector<LinearConstraint> cbf_constraints;
    const double half_T = 0.5 * config_.step_period_sec;
    for (const auto& sp : swing_specs) {
      const double hip_x = state.x + c * sp.hx - s * sp.hy;
      const double hip_y = state.y + s * sp.hx + c * sp.hy;
      const double local_dx = half_T * cmd_raw.vx + config_.capture_gain_kv * (state.vx - cmd_raw.vx);
      const double local_dy = half_T * cmd_raw.vy + config_.capture_gain_kv * (state.vy - cmd_raw.vy);
      const double nom_x = hip_x + c * local_dx - s * local_dy;
      const double nom_y = hip_y + s * local_dx + c * local_dy;
      collectCbfConstraints(foothold_map, base_map, hip_x, hip_y, state.yaw,
                            nom_x, nom_y, cbf_constraints);
    }

    bool cbf_triggered = false;
    cmd_qp = solveCbfQp(cmd_raw, accel_ref, enforce_accel, cbf_constraints, cbf_triggered);
    if (cbf_triggered) {
      res.cbf_active = true;
      res.velocity_modulated = true;
    }
  }
  res.cmd_safe = cmd_qp;

  // Step 2: Project and snap swing foothold(s) at the CBF-QP filtered command
  std::vector<FootstepTarget> swing_targets;
  swing_targets.reserve(swing_specs.size());
  bool all_feasible = true;
  bool any_snapped = false;
  for (const auto& sp : swing_specs) {
    FootstepTarget tgt = projectAndSnapStep(
        foothold_map, base_map, state.x, state.y, state.yaw, state.vx, state.vy, res.cmd_safe,
        sp.foot_id, sp.other_x, sp.other_y, sp.hx, sp.hy, true);
    if (!tgt.is_feasible) {
      all_feasible = false;
    }
    if (tgt.is_snapped) {
      any_snapped = true;
    }
    swing_targets.push_back(tgt);
  }

  // Fallback deceleration/steering recovery if CBF-QP command still lands on an uncrossable foothold
  if (!all_feasible) {
    static constexpr double kScales[] = {0.75, 0.50, 0.25, 0.0};
    static constexpr double kYawOffsets[] = {0.0, 0.25, -0.25, 0.50, -0.50};

    bool recovered = false;
    for (double sc : kScales) {
      for (double dw : kYawOffsets) {
        if (sc == 0.0 && dw != 0.0) {
          continue;
        }
        nav2_terrain_plugins::ControlCmd cand{
            res.cmd_safe.vx * sc,
            res.cmd_safe.vy * sc,
            std::clamp(res.cmd_safe.wz * sc + dw * (1.0 - sc * 0.5), -config_.wz_max, config_.wz_max),
        };
        if (sc > 0.0) {
          cand = projectBoxAndEllipsoid(cand, accel_ref, enforce_accel);
        }

        std::vector<FootstepTarget> cand_targets;
        cand_targets.reserve(swing_specs.size());
        bool cand_ok = true;
        for (const auto& sp : swing_specs) {
          FootstepTarget ct = projectAndSnapStep(
              foothold_map, base_map, state.x, state.y, state.yaw, state.vx, state.vy, cand,
              sp.foot_id, sp.other_x, sp.other_y, sp.hx, sp.hy, true);
          if (!ct.is_feasible) {
            cand_ok = false;
            break;
          }
          cand_targets.push_back(ct);
        }
        if (cand_ok) {
          res.cmd_safe = cand;
          res.velocity_modulated = true;
          swing_targets = std::move(cand_targets);
          recovered = true;
          break;
        }
      }
      if (recovered) {
        break;
      }
    }

    if (!recovered) {
      res.cmd_safe = nav2_terrain_plugins::ControlCmd{0.0, 0.0, 0.0};
      res.safe_to_proceed = false;
      res.velocity_modulated = true;
    }
  } else if (any_snapped && config_.gait_mode == RobotGaitMode::kBiped2Foot) {
    // Gentle velocity modulation toward snapped foothold center for biped precision
    const auto& step1 = swing_targets[0];
    const auto& sp = swing_specs[0];
    const double hip_x = state.x + c * sp.hx - s * sp.hy;
    const double hip_y = state.y + s * sp.hx + c * sp.hy;
    const double dx_w = step1.x - hip_x;
    const double dy_w = step1.y - hip_y;
    const double req_vx = (c * dx_w + s * dy_w) / (0.5 * config_.step_period_sec);
    const double req_vy = (-s * dx_w + c * dy_w) / (0.5 * config_.step_period_sec);

    const double b = config_.velocity_snap_blend;
    nav2_terrain_plugins::ControlCmd blended{
        (1.0 - b) * res.cmd_safe.vx + b * std::clamp(req_vx, -config_.vx_max_rev, config_.vx_max_fwd),
        (1.0 - b) * res.cmd_safe.vy + b * std::clamp(req_vy, -config_.vy_max, config_.vy_max),
        res.cmd_safe.wz,
    };
    res.cmd_safe = projectBoxAndEllipsoid(blended, enforce_accel ? accel_ref : res.cmd_safe, true);
    res.velocity_modulated = true;
  }

  for (const auto& t : swing_targets) {
    res.steps.push_back(t);
  }

  // Project Step 2 (lookahead alternating swing step)
  const double pred_x =
      state.x + (c * res.cmd_safe.vx - s * res.cmd_safe.vy) * config_.step_period_sec;
  const double pred_y =
      state.y + (s * res.cmd_safe.vx + c * res.cmd_safe.vy) * config_.step_period_sec;
  const double pred_yaw = state.yaw + res.cmd_safe.wz * config_.step_period_sec;

  if (config_.gait_mode == RobotGaitMode::kBiped2Foot) {
    const std::uint8_t foot2 = (swing_specs[0].foot_id + 1) % 2;
    const double side2 = (foot2 == 0) ? 1.0 : -1.0;
    FootstepTarget step2 = projectAndSnapStep(
        foothold_map, base_map, pred_x, pred_y, pred_yaw, res.cmd_safe.vx, res.cmd_safe.vy,
        res.cmd_safe, foot2, swing_targets[0].x, swing_targets[0].y,
        0.0, side2 * config_.hip_half_width_m, true);
    res.steps.push_back(step2);
  } else {
    const bool next_pair_a = (next_swing_foot % 2 != 0);
    const std::uint8_t f2_front = next_pair_a ? 0 : 1;
    const std::uint8_t f2_hind = next_pair_a ? 3 : 2;
    const double y2_front = next_pair_a ? config_.hip_half_width_m : -config_.hip_half_width_m;
    const double y2_hind = next_pair_a ? -config_.hip_half_width_m : config_.hip_half_width_m;
    res.steps.push_back(projectAndSnapStep(
        foothold_map, base_map, pred_x, pred_y, pred_yaw, res.cmd_safe.vx, res.cmd_safe.vy,
        res.cmd_safe, f2_front, swing_targets[0].x, swing_targets[0].y,
        config_.hip_half_length_m, y2_front, true));
    res.steps.push_back(projectAndSnapStep(
        foothold_map, base_map, pred_x, pred_y, pred_yaw, res.cmd_safe.vx, res.cmd_safe.vy,
        res.cmd_safe, f2_hind, swing_targets.back().x, swing_targets.back().y,
        -config_.hip_half_length_m, y2_hind, true));
  }

  // Terrain hints for locomotion swing-height & gait adaptation
  float max_step_ahead = swing_targets[0].step_height;
  float min_conf = swing_targets[0].foothold_score;
  for (const auto& s_tgt : res.steps) {
    max_step_ahead = std::max(max_step_ahead, s_tgt.step_height);
    min_conf = std::min(min_conf, s_tgt.foothold_score);
  }

  float max_slope_ahead = 0.0F;
  const auto* m = base_map ? base_map : foothold_map;
  if (m) {
    for (double d = 0.15; d <= 0.75; d += 0.15) {
      const double wx = state.x + c * d;
      const double wy = state.y + s * d;
      if (!m->isInside(wx, wy)) {
        continue;
      }
      if (m->hasLayer("step_height")) {
        const float sh = m->sampleNearestWorld("step_height", wx, wy);
        if (std::isfinite(sh)) {
          max_step_ahead = std::max(max_step_ahead, sh);
        }
      }
      if (m->hasLayer("slope")) {
        const float sl = m->sampleNearestWorld("slope", wx, wy);
        if (std::isfinite(sl)) {
          max_slope_ahead = std::max(max_slope_ahead, sl);
        }
      }
    }
  }

  res.hints.step_height_ahead = max_step_ahead;
  res.hints.local_slope_rad = max_slope_ahead;
  res.hints.foothold_confidence = min_conf;
  res.hints.recommended_swing_height = static_cast<float>(std::clamp(
      config_.base_swing_height_m + static_cast<double>(max_step_ahead) +
          config_.swing_clearance_margin_m,
      config_.base_swing_height_m, config_.max_swing_height_m));

  if (!res.safe_to_proceed) {
    res.hints.recommended_gait = 3;  // CAUTIOUS
  } else if (max_step_ahead > 0.06F) {
    res.hints.recommended_gait = 2;  // STAIR
  } else if (max_slope_ahead > static_cast<float>(8.0 * M_PI / 180.0)) {
    res.hints.recommended_gait = 1;  // SLOPE
  } else {
    res.hints.recommended_gait = 0;  // FLAT
  }

  return res;
}

}  // namespace footstep_feasibility
