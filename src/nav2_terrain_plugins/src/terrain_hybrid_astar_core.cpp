#include "nav2_terrain_plugins/terrain_hybrid_astar_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <unordered_map>

namespace nav2_terrain_plugins {

namespace {

struct Primitive {
  double local_dx{0.0};
  double local_dy{0.0};
  double dyaw{0.0};
  double arc_len{0.0};
  bool is_sidestep{false};
  bool is_reverse{false};
  bool is_inplace{false};
};

struct NodeRecord {
  Pose2D pose{};
  double g{0.0};
  double f{0.0};
  int parent{-1};
  std::uint64_t key{0};
  bool closed{false};
};

struct PQItem {
  double f{0.0};
  int idx{0};
  bool operator>(const PQItem& other) const { return f > other.f; }
};

inline std::uint64_t packStateKey(int ix, int iy, int iyaw) {
  const std::uint64_t ux = static_cast<std::uint32_t>(ix + 100000);
  const std::uint64_t uy = static_cast<std::uint32_t>(iy + 100000);
  const std::uint64_t uyaw = static_cast<std::uint32_t>(iyaw);
  return (ux << 42) | (uy << 20) | uyaw;
}

}  // namespace

TerrainHybridAStarCore::TerrainHybridAStarCore(const HybridAStarConfig& config)
    : config_(config) {}

double TerrainHybridAStarCore::normalizeAngle(double angle) {
  while (angle > M_PI) angle -= 2.0 * M_PI;
  while (angle < -M_PI) angle += 2.0 * M_PI;
  return angle;
}

void TerrainHybridAStarCore::computeSlopeRollPitch(double yaw, double nx, double ny,
                                                   double& sin_pitch, double& sin_roll) {
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  // Forward unit vector projected onto horizontal plane: (c, s, 0)
  // Lateral-left unit vector: (-s, c, 0)
  sin_pitch = -(nx * c + ny * s);
  sin_roll = -nx * s + ny * c;
}

TerrainHybridAStarCore::LayerIndices TerrainHybridAStarCore::resolveIndices(
    const terrain_elevation_mapping::TerrainMap* map) {
  LayerIndices idx;
  if (!map) return idx;
  idx.valid = true;
  idx.has_trav = map->hasLayer("traversability_base");
  if (idx.has_trav) idx.trav = map->layerIndex("traversability_base");
  idx.has_normals = map->hasLayer("normal_x") && map->hasLayer("normal_y");
  if (idx.has_normals) {
    idx.nx = map->layerIndex("normal_x");
    idx.ny = map->layerIndex("normal_y");
    idx.nz = map->hasLayer("normal_z") ? map->layerIndex("normal_z") : idx.ny;
  }
  idx.has_slope = map->hasLayer("slope");
  if (idx.has_slope) idx.slope = map->layerIndex("slope");
  return idx;
}

TerrainHybridAStarCore::CellQuery TerrainHybridAStarCore::queryState(
    const terrain_elevation_mapping::TerrainMap* map,
    const LayerIndices& idx,
    double x, double y, double yaw,
    const ExtraCostFn& extra_cost_fn) const {
  CellQuery q;

  // Check center + lateral robot shoulders so body footprint doesn't clip cliffs/walls
  const double sx = -std::sin(yaw) * config_.robot_half_width_m;
  const double sy = std::cos(yaw) * config_.robot_half_width_m;
  const double check_pts[3][2] = {{x, y}, {x + sx, y + sy}, {x - sx, y - sy}};

  for (int i = 0; i < 3; ++i) {
    const double cx = check_pts[i][0];
    const double cy = check_pts[i][1];

    if (extra_cost_fn) {
      const unsigned char c = extra_cost_fn(cx, cy);
      // Costmap2D already inflates INSCRIBED (253) by robot_radius for center (i == 0);
      // avoid double-counting robot_radius on lateral shoulders (only reject true LETHAL 254).
      const bool blocked = (i == 0) ? (c >= 253 && c != 255) : (c == 254);
      if (blocked) {
        q.passable = false;
        q.traversability = 0.0;
        return q;
      }
    }

    if (idx.valid && idx.has_trav && map->isInside(cx, cy)) {
      const float t = map->sampleNearestWorld(idx.trav, cx, cy);
      if (std::isfinite(t)) {
        if (t <= static_cast<float>(config_.lethal_traversability_thresh)) {
          q.passable = false;
          q.traversability = 0.0;
          return q;
        }
        if (i == 0) {
          q.traversability = std::clamp(static_cast<double>(t), 0.0, 1.0);
        } else {
          q.traversability = std::min(q.traversability, std::clamp(static_cast<double>(t), 0.0, 1.0));
        }
      } else if (i == 0) {
        q.traversability = config_.unknown_traversability_default;
      }
    } else if (i == 0) {
      q.traversability = config_.unknown_traversability_default;
    }
  }

  if (idx.valid && idx.has_normals && map->isInside(x, y)) {
    int gx = 0, gy = 0;
    if (map->worldToGrid(x, y, gx, gy)) {
      const float nx = map->at(idx.nx, gx, gy);
      const float ny = map->at(idx.ny, gx, gy);
      const float nz = map->hasLayer("normal_z") ? map->at(idx.nz, gx, gy) : 1.0F;
      if (std::isfinite(nx) && std::isfinite(ny) && std::isfinite(nz)) {
        const double norm = std::sqrt(nx * nx + ny * ny + nz * nz);
        if (norm > 1.0e-3) {
          q.nx = nx / norm;
          q.ny = ny / norm;
          q.nz = nz / norm;
        }
      }
      if (idx.has_slope) {
        const float sl = map->at(idx.slope, gx, gy);
        if (std::isfinite(sl)) {
          q.slope_rad = static_cast<double>(sl);
        }
      } else {
        q.slope_rad = std::acos(std::clamp(q.nz, 0.0, 1.0));
      }
    }
  }
  return q;
}

HybridAStarResult TerrainHybridAStarCore::plan(
    const terrain_elevation_mapping::TerrainMap* map,
    const Pose2D& start,
    const Pose2D& goal,
    const ExtraCostFn& extra_cost_fn) const {
  HybridAStarResult result;
  const LayerIndices idx = resolveIndices(map);

  const auto start_q = queryState(map, idx, start.x, start.y, start.yaw, extra_cost_fn);
  if (!start_q.passable) {
    bool center_lethal = false;
    if (extra_cost_fn && extra_cost_fn(start.x, start.y) == 254) {
      center_lethal = true;
    }
    if (idx.valid && idx.has_trav && map->isInside(start.x, start.y)) {
      const float t = map->sampleNearestWorld(idx.trav, start.x, start.y);
      if (std::isfinite(t) && t <= static_cast<float>(config_.lethal_traversability_thresh)) {
        center_lethal = true;
      }
    }
    if (center_lethal) {
      return result;
    }
  }

  const double res = std::max(0.02, config_.planner_resolution_m);
  const int n_bins = std::max(8, config_.num_heading_bins);
  const double yaw_step = 2.0 * M_PI / static_cast<double>(n_bins);
  const double ds = config_.step_length_m;
  const double d_side = config_.sidestep_length_m;
  const double d_rev = config_.reverse_length_m;

  const std::vector<Primitive> primitives = {
      {ds, 0.0, 0.0, ds, false, false, false},
      {ds * 0.98, ds * 0.19, yaw_step, ds, false, false, false},
      {ds * 0.98, -ds * 0.19, -yaw_step, ds, false, false, false},
      {ds * 0.92, ds * 0.38, 2.0 * yaw_step, ds, false, false, false},
      {ds * 0.92, -ds * 0.38, -2.0 * yaw_step, ds, false, false, false},
      {0.0, d_side, 0.0, d_side, true, false, false},
      {0.0, -d_side, 0.0, d_side, true, false, false},
      {-d_rev, 0.0, 0.0, d_rev, false, true, false},
      {0.0, 0.0, yaw_step, 0.05, false, false, true},
      {0.0, 0.0, -yaw_step, 0.05, false, false, true},
  };

  auto discretize = [&](const Pose2D& p) {
    const int ix = static_cast<int>(std::llround(p.x / res));
    const int iy = static_cast<int>(std::llround(p.y / res));
    const double ny = normalizeAngle(p.yaw);
    int iyaw = static_cast<int>(std::llround((ny + M_PI) / yaw_step)) % n_bins;
    if (iyaw < 0) iyaw += n_bins;
    return packStateKey(ix, iy, iyaw);
  };

  auto heuristic = [&](const Pose2D& p) {
    const double dist = std::hypot(goal.x - p.x, goal.y - p.y);
    const double dyaw = std::abs(normalizeAngle(goal.yaw - p.yaw));
    const double yaw_weight = (dist < 0.8) ? 0.35 : 0.05;
    return config_.heuristic_weight * dist + yaw_weight * dyaw;
  };

  std::vector<NodeRecord> nodes;
  nodes.reserve(4096);
  std::unordered_map<std::uint64_t, int> state_to_idx;
  state_to_idx.reserve(4096);
  std::priority_queue<PQItem, std::vector<PQItem>, std::greater<PQItem>> open;

  const std::uint64_t start_key = discretize(start);
  nodes.push_back(NodeRecord{start, 0.0, heuristic(start), -1, start_key, false});
  state_to_idx[start_key] = 0;
  open.push(PQItem{nodes[0].f, 0});

  const double sin_max_roll = std::sin(config_.max_roll_rad);
  int goal_idx = -1;
  int best_closest_idx = 0;
  double best_goal_dist = std::hypot(goal.x - start.x, goal.y - start.y);

  // Bounding box around start/goal to prevent runaway search on unreachable goals
  const double search_bound =
      std::max(8.0, std::hypot(goal.x - start.x, goal.y - start.y) + 6.0);

  while (!open.empty() && result.expansions < config_.max_expansions) {
    const PQItem top = open.top();
    open.pop();

    const int cur_idx = top.idx;
    if (nodes[cur_idx].closed || top.f > nodes[cur_idx].f + 1.0e-9) {
      continue;
    }
    nodes[cur_idx].closed = true;
    ++result.expansions;

    const Pose2D cur_pose = nodes[cur_idx].pose;
    const double dist_to_goal = std::hypot(goal.x - cur_pose.x, goal.y - cur_pose.y);
    const double yaw_err = std::abs(normalizeAngle(goal.yaw - cur_pose.yaw));

    const auto cur_q = queryState(map, idx, cur_pose.x, cur_pose.y, cur_pose.yaw, extra_cost_fn);
    double sin_pitch_cur = 0.0, sin_roll_cur = 0.0;
    computeSlopeRollPitch(cur_pose.yaw, cur_q.nx, cur_q.ny, sin_pitch_cur, sin_roll_cur);

    if (dist_to_goal < best_goal_dist) {
      best_goal_dist = dist_to_goal;
      best_closest_idx = cur_idx;
    }

    if (dist_to_goal <= config_.goal_xy_tolerance_m && yaw_err <= config_.goal_yaw_tolerance_rad) {
      goal_idx = cur_idx;
      break;
    }

    for (const auto& prim : primitives) {
      const double c = std::cos(cur_pose.yaw);
      const double s = std::sin(cur_pose.yaw);
      Pose2D next_pose;
      next_pose.x = cur_pose.x + c * prim.local_dx - s * prim.local_dy;
      next_pose.y = cur_pose.y + s * prim.local_dx + c * prim.local_dy;
      next_pose.yaw = normalizeAngle(cur_pose.yaw + prim.dyaw);

      if (std::hypot(next_pose.x - start.x, next_pose.y - start.y) > search_bound) {
        continue;
      }

      // Check midpoint & endpoint for obstacle clearance
      if (!prim.is_inplace) {
        const double mx = 0.5 * (cur_pose.x + next_pose.x);
        const double my = 0.5 * (cur_pose.y + next_pose.y);
        const auto mid_q = queryState(map, idx, mx, my, next_pose.yaw, extra_cost_fn);
        if (!mid_q.passable) {
          continue;
        }
      }

      const auto nq = queryState(map, idx, next_pose.x, next_pose.y, next_pose.yaw, extra_cost_fn);
      if (!nq.passable) {
        continue;
      }

      double sin_pitch = 0.0, sin_roll = 0.0;
      computeSlopeRollPitch(next_pose.yaw, nq.nx, nq.ny, sin_pitch, sin_roll);

      const bool reduces_roll = std::abs(sin_roll) < (std::abs(sin_roll_cur) - 1.0e-3);
      if (prim.is_inplace && nq.slope_rad > config_.max_inplace_turn_slope_rad && !reduces_roll) {
        continue;
      }

      double recovery_roll_pen = 0.0;
      if (std::abs(sin_roll) > sin_max_roll) {
        if (std::abs(sin_roll_cur) > sin_max_roll && reduces_roll) {
          recovery_roll_pen = 4.0 * config_.weight_roll * (sin_roll * sin_roll);
        } else {
          continue;
        }
      }

      const double trav_pen = config_.weight_traversability * (1.0 - nq.traversability);
      const double pitch_pen = config_.weight_pitch * (sin_pitch * sin_pitch);
      const double roll_pen = config_.weight_roll * (sin_roll * sin_roll) + recovery_roll_pen;
      const double side_pen = prim.is_sidestep ? config_.weight_sidestep : 0.0;
      const double rev_pen = prim.is_reverse ? config_.weight_reverse : 0.0;
      const double dyaw_pen = config_.weight_yaw_change * std::abs(prim.dyaw);

      const double edge_cost =
          prim.arc_len * (1.0 + trav_pen + pitch_pen + roll_pen + side_pen + rev_pen) + dyaw_pen;
      const double new_g = nodes[cur_idx].g + edge_cost;

      const std::uint64_t key = discretize(next_pose);
      auto it = state_to_idx.find(key);
      if (it == state_to_idx.end()) {
        const int new_idx = static_cast<int>(nodes.size());
        const double f = new_g + heuristic(next_pose);
        nodes.push_back(NodeRecord{next_pose, new_g, f, cur_idx, key, false});
        state_to_idx[key] = new_idx;
        open.push(PQItem{f, new_idx});
      } else {
        const int existing_idx = it->second;
        if (!nodes[existing_idx].closed && new_g < nodes[existing_idx].g) {
          nodes[existing_idx].g = new_g;
          nodes[existing_idx].f = new_g + heuristic(next_pose);
          nodes[existing_idx].pose = next_pose;
          nodes[existing_idx].parent = cur_idx;
          open.push(PQItem{nodes[existing_idx].f, existing_idx});
        }
      }
    }
  }

  // Fallback: if exact heading at goal wasn't reached, accept closest position within tolerance
  if (goal_idx < 0 && best_goal_dist <= config_.goal_xy_tolerance_m * 1.5) {
    goal_idx = best_closest_idx;
  }

  if (goal_idx < 0) {
    return result;
  }

  std::vector<Pose2D> raw_path;
  int trace = goal_idx;
  while (trace >= 0) {
    raw_path.push_back(nodes[trace].pose);
    trace = nodes[trace].parent;
  }
  std::reverse(raw_path.begin(), raw_path.end());
  if (!raw_path.empty()) {
    raw_path.back() = goal;
  }

  result.total_cost = nodes[goal_idx].g;
  result.path = config_.enable_smoothing ? smoothPath(map, idx, raw_path, extra_cost_fn) : raw_path;
  result.success = !result.path.empty();
  return result;
}

std::vector<Pose2D> TerrainHybridAStarCore::smoothPath(
    const terrain_elevation_mapping::TerrainMap* map,
    const LayerIndices& idx,
    const std::vector<Pose2D>& raw_path,
    const ExtraCostFn& extra_cost_fn) const {
  if (raw_path.size() <= 2) {
    return raw_path;
  }
  std::vector<Pose2D> smoothed = raw_path;
  const double sin_max_roll = std::sin(config_.max_roll_rad);

  for (int iter = 0; iter < 15; ++iter) {
    for (std::size_t i = 1; i + 1 < smoothed.size(); ++i) {
      const double cx = 0.5 * (smoothed[i - 1].x + smoothed[i + 1].x);
      const double cy = 0.5 * (smoothed[i - 1].y + smoothed[i + 1].y);
      const double nx = 0.65 * smoothed[i].x + 0.35 * cx;
      const double ny = 0.65 * smoothed[i].y + 0.35 * cy;

      const auto q = queryState(map, idx, nx, ny, smoothed[i].yaw, extra_cost_fn);
      if (!q.passable) {
        continue;
      }
      double sp = 0.0, sr = 0.0;
      computeSlopeRollPitch(smoothed[i].yaw, q.nx, q.ny, sp, sr);
      if (std::abs(sr) <= sin_max_roll) {
        smoothed[i].x = nx;
        smoothed[i].y = ny;
      }
    }
  }
  return smoothed;
}

}  // namespace nav2_terrain_plugins
