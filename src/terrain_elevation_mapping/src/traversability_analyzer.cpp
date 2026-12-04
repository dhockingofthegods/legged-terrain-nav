#include "terrain_elevation_mapping/traversability_analyzer.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <vector>
#ifdef _OPENMP
#include <omp.h>
#endif

namespace terrain_elevation_mapping {

TraversabilityAnalyzer::TraversabilityAnalyzer(const RobotTerrainProfile& profile)
    : profile_(profile) {}

std::vector<std::pair<int, int>> TraversabilityAnalyzer::buildDiskOffsets(double radius_m,
                                                                        double resolution_m) {
  std::vector<std::pair<int, int>> offsets;
  const int r_cells = std::max(1, static_cast<int>(std::ceil(radius_m / resolution_m)));
  const double r2 = (radius_m + 1.0e-6) * (radius_m + 1.0e-6);
  for (int dy = -r_cells; dy <= r_cells; ++dy) {
    for (int dx = -r_cells; dx <= r_cells; ++dx) {
      const double dist2 = (dx * resolution_m) * (dx * resolution_m) +
                           (dy * resolution_m) * (dy * resolution_m);
      if (dist2 <= r2) {
        offsets.emplace_back(dx, dy);
      }
    }
  }
  return offsets;
}

void TraversabilityAnalyzer::analyze(TerrainMap& map,
                                     double robot_x,
                                     double robot_y,
                                     double active_sensor_radius_m) const {
  const int nx_cells = map.sizeX();
  const int ny_cells = map.sizeY();
  const double res = map.resolution();

  const std::size_t idx_elev = map.layerIndex("elevation");
  const bool has_ceil = map.hasLayer("ceiling_elevation");
  const std::size_t idx_ceil = has_ceil ? map.layerIndex("ceiling_elevation") : 0;
  const std::size_t idx_nx = map.layerIndex("normal_x");
  const std::size_t idx_ny = map.layerIndex("normal_y");
  const std::size_t idx_nz = map.layerIndex("normal_z");
  const std::size_t idx_slope = map.layerIndex("slope");
  const std::size_t idx_rough = map.layerIndex("roughness");
  const std::size_t idx_step = map.layerIndex("step_height");
  const std::size_t idx_cliff = map.layerIndex("cliff_margin");
  const std::size_t idx_trav = map.layerIndex("traversability_base");
  const std::size_t idx_foot = map.layerIndex("foothold_score");

  struct NeighborOffset {
    int dx;
    int dy;
    double px;
    double py;
    bool in_pca;
    bool in_step;
  };
  std::vector<NeighborOffset> nbr_offsets;
  int pad = 1;
  {
    const double max_r =
        std::max({profile_.pca_radius_m, profile_.step_radius_m, profile_.cliff_radius_m});
    const int r_cells = std::max(1, static_cast<int>(std::ceil(max_r / res)));
    pad = r_cells;
    const int stride = (res < 0.03) ? 2 : 1;
    const double max_r2 = (max_r + 1.0e-6) * (max_r + 1.0e-6);
    const double pca_r2 = (profile_.pca_radius_m + 1.0e-6) * (profile_.pca_radius_m + 1.0e-6);
    const double step_r2 = (profile_.step_radius_m + 1.0e-6) * (profile_.step_radius_m + 1.0e-6);
    for (int dy = -r_cells; dy <= r_cells; dy += stride) {
      for (int dx = -r_cells; dx <= r_cells; dx += stride) {
        const double px = static_cast<double>(dx) * res;
        const double py = static_cast<double>(dy) * res;
        const double d2 = px * px + py * py;
        if (d2 <= max_r2) {
          nbr_offsets.push_back(NeighborOffset{dx, dy, px, py, d2 <= pca_r2, d2 <= step_r2});
        }
      }
    }
  }
  const auto erosion_offsets = buildDiskOffsets(profile_.edge_erosion_m, res);

  // Copy elevation into contiguous NaN-padded buffer to eliminate circular-index & bounds checks
  const int pad_w = nx_cells + 2 * pad;
  const int pad_h = ny_cells + 2 * pad;
  std::vector<float> elev_pad(static_cast<std::size_t>(pad_w) * static_cast<std::size_t>(pad_h),
                              TerrainMap::kNaN);
  std::vector<float> raw_elev;
  map.copyLayerRowMajor(idx_elev, raw_elev);
  for (int gy = 0; gy < ny_cells; ++gy) {
    std::copy_n(raw_elev.data() + static_cast<std::size_t>(gy) * static_cast<std::size_t>(nx_cells),
                nx_cells,
                elev_pad.data() + static_cast<std::size_t>(gy + pad) * static_cast<std::size_t>(pad_w) +
                    pad);
  }

  const double active_cliff_r = std::max(0.0, active_sensor_radius_m - profile_.cliff_radius_m);
  const double active_cliff_r2 = active_cliff_r * active_cliff_r;
  const double blind_r2 = profile_.blind_zone_radius_m * profile_.blind_zone_radius_m;

  // Pass 1: Geometry (PCA normal, slope, roughness, step_height, cliff_margin, traversability_base)
#ifdef _OPENMP
  const int n_threads = std::min(4, omp_get_max_threads());
#pragma omp parallel for schedule(static) num_threads(n_threads)
#endif
  for (int gy = 0; gy < ny_cells; ++gy) {
    const int py_c = gy + pad;
    for (int gx = 0; gx < nx_cells; ++gx) {
      const int px_c = gx + pad;
      const float h_center = elev_pad[static_cast<std::size_t>(py_c) * pad_w + px_c];
      if (!std::isfinite(h_center)) {
        map.at(idx_nx, gx, gy) = TerrainMap::kNaN;
        map.at(idx_ny, gx, gy) = TerrainMap::kNaN;
        map.at(idx_nz, gx, gy) = TerrainMap::kNaN;
        map.at(idx_slope, gx, gy) = TerrainMap::kNaN;
        map.at(idx_rough, gx, gy) = TerrainMap::kNaN;
        map.at(idx_step, gx, gy) = TerrainMap::kNaN;
        map.at(idx_cliff, gx, gy) = TerrainMap::kNaN;
        map.at(idx_trav, gx, gy) = TerrainMap::kNaN;
        map.at(idx_foot, gx, gy) = TerrainMap::kNaN;
        continue;
      }

      // Single merged neighborhood pass over contiguous padded buffer
      int count = 0;
      double sum_x = 0.0, sum_y = 0.0, sum_z = 0.0;
      double sum_xx = 0.0, sum_xy = 0.0, sum_xz = 0.0;
      double sum_yy = 0.0, sum_yz = 0.0, sum_zz = 0.0;
      double min_pz = 1.0e9, max_pz = -1.0e9;

      int step_n = 0;
      float min1 = 1.0e9F, min2 = 1.0e9F;
      float max1 = -1.0e9F, max2 = -1.0e9F;

      int total_cliff_nbrs = 0;
      int nan_cliff_nbrs = 0;
      double cliff_margin = 0.0;

      for (const auto& nbr : nbr_offsets) {
        const float hz = elev_pad[static_cast<std::size_t>(py_c + nbr.dy) * pad_w + (px_c + nbr.dx)];
        ++total_cliff_nbrs;
        if (!std::isfinite(hz)) {
          ++nan_cliff_nbrs;
          continue;
        }
        if (static_cast<double>(h_center - hz) > profile_.drop_cliff_m) {
          cliff_margin = 1.0;
        }

        if (nbr.in_pca) {
          const double pz = static_cast<double>(hz - h_center);
          min_pz = std::min(min_pz, pz);
          max_pz = std::max(max_pz, pz);
          sum_x += nbr.px;
          sum_y += nbr.py;
          sum_z += pz;
          sum_xx += nbr.px * nbr.px;
          sum_xy += nbr.px * nbr.py;
          sum_xz += nbr.px * pz;
          sum_yy += nbr.py * nbr.py;
          sum_yz += nbr.py * pz;
          sum_zz += pz * pz;
          ++count;
        }

        if (nbr.in_step) {
          ++step_n;
          if (hz < min1) {
            min2 = min1;
            min1 = hz;
          } else if (hz < min2) {
            min2 = hz;
          }
          if (hz > max1) {
            max2 = max1;
            max1 = hz;
          } else if (hz > max2) {
            max2 = hz;
          }
        }
      }

      // Detect optically shadowed negative-obstacle cliffs (deck -> NaN shadow -> deep pit floor)
      if (nan_cliff_nbrs >= 2 && cliff_margin < 1.0) {
        static constexpr int kDirs[8][2] = {
            {1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};
        const double max_shadow_m = 0.55;
        const int max_steps = std::max(2, static_cast<int>(std::ceil(max_shadow_m / res)));
        for (const auto& dir : kDirs) {
          const double step_len =
              res * std::hypot(static_cast<double>(dir[0]), static_cast<double>(dir[1]));
          bool saw_nan = false;
          for (int st = 1; st <= max_steps; ++st) {
            const double d = static_cast<double>(st) * step_len;
            if (d > max_shadow_m) break;
            if (!saw_nan && d > profile_.cliff_radius_m + 1.0e-6) break;
            const int sx = gx + st * dir[0];
            const int sy = gy + st * dir[1];
            if (sx < 0 || sx >= nx_cells || sy < 0 || sy >= ny_cells) break;
            const float hz = elev_pad[static_cast<std::size_t>(sy + pad) * pad_w + (sx + pad)];
            if (!std::isfinite(hz)) {
              saw_nan = true;
              continue;
            }
            if (saw_nan) {
              if (static_cast<double>(h_center - hz) > profile_.drop_cliff_m) {
                cliff_margin = 1.0;
              }
              break;
            }
          }
          if (cliff_margin >= 1.0) break;
        }
      }

      auto solvePca = [](int n, double sx, double sy, double sz,
                         double sxx, double sxy, double sxz,
                         double syy, double syz, double szz,
                         Eigen::Vector3d& out_n, double& out_slope, double& out_rough) {
        const double inv_n = 1.0 / static_cast<double>(n);
        const double mx = sx * inv_n;
        const double my = sy * inv_n;
        const double mz = sz * inv_n;

        Eigen::Matrix3d cov;
        cov(0, 0) = sxx * inv_n - mx * mx;
        cov(0, 1) = cov(1, 0) = sxy * inv_n - mx * my;
        cov(0, 2) = cov(2, 0) = sxz * inv_n - mx * mz;
        cov(1, 1) = syy * inv_n - my * my;
        cov(1, 2) = cov(2, 1) = syz * inv_n - my * mz;
        cov(2, 2) = szz * inv_n - mz * mz;

        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver;
        solver.computeDirect(cov, Eigen::ComputeEigenvectors);
        const double min_eval = std::max(0.0, solver.eigenvalues()(0));
        out_n = solver.eigenvectors().col(0);
        if (out_n.z() < 0.0) {
          out_n = -out_n;
        }
        out_slope = std::acos(std::clamp(out_n.z(), 0.0, 1.0));
        out_rough = std::sqrt(min_eval);
      };

      Eigen::Vector3d normal(0.0, 0.0, 1.0);
      double slope_rad = 0.0;
      double roughness_m = 0.0;

      if (count >= 4) {
        solvePca(count, sum_x, sum_y, sum_z, sum_xx, sum_xy, sum_xz, sum_yy, sum_yz, sum_zz,
                 normal, slope_rad, roughness_m);
      }

      double step_h = 0.0;
      if (step_n >= 4) {
        step_h = static_cast<double>(max2 - min2);
      } else if (step_n >= 2) {
        step_h = static_cast<double>(max1 - min1);
      }

      // On discrete climbable stair transitions, compute within-tread subplane slope/roughness
      const double pca_h_range = (count >= 4) ? (max_pz - min_pz) : 0.0;
      const double eff_step = std::max(step_h, pca_h_range);
      if (slope_rad > profile_.max_slope_rad && eff_step > 0.05 &&
          eff_step <= profile_.lethal_step_m && count >= 6) {
        int sub_count = 0;
        double sub_x = 0.0, sub_y = 0.0, sub_z = 0.0;
        double sub_xx = 0.0, sub_xy = 0.0, sub_xz = 0.0;
        double sub_yy = 0.0, sub_yz = 0.0, sub_zz = 0.0;
        for (const auto& nbr : nbr_offsets) {
          if (!nbr.in_pca) continue;
          const int sx = gx + nbr.dx;
          const int sy = gy + nbr.dy;
          if (sx < 0 || sx >= nx_cells || sy < 0 || sy >= ny_cells) continue;
          const float hz = map.at(idx_elev, sx, sy);
          if (!std::isfinite(hz)) continue;
          const double pz = static_cast<double>(hz - h_center);
          if (std::abs(pz) <= 0.045) {
            sub_x += nbr.px;
            sub_y += nbr.py;
            sub_z += pz;
            sub_xx += nbr.px * nbr.px;
            sub_xy += nbr.px * nbr.py;
            sub_xz += nbr.px * pz;
            sub_yy += nbr.py * nbr.py;
            sub_yz += nbr.py * pz;
            sub_zz += pz * pz;
            ++sub_count;
          }
        }
        if (sub_count >= 5) {
          Eigen::Vector3d sub_n;
          double sub_slope = 0.0, sub_rough = 0.0;
          solvePca(sub_count, sub_x, sub_y, sub_z, sub_xx, sub_xy, sub_xz, sub_yy, sub_yz, sub_zz,
                   sub_n, sub_slope, sub_rough);
          slope_rad = sub_slope;
          roughness_m = sub_rough;
        }
      }

      // Apply NaN-fraction cliff margin inside observed sensor ring
      double wx = 0.0, wy = 0.0;
      map.gridToWorld(gx, gy, wx, wy);
      const double dist_robot2 = (wx - robot_x) * (wx - robot_x) + (wy - robot_y) * (wy - robot_y);
      const bool inside_observed_ring =
          (dist_robot2 >= blind_r2) && (dist_robot2 <= active_cliff_r2);

      if (inside_observed_ring && total_cliff_nbrs > 0) {
        const double nan_frac =
            static_cast<double>(nan_cliff_nbrs) / static_cast<double>(total_cliff_nbrs);
        if (nan_frac > profile_.nan_cliff_thresh) {
          const double scaled =
              (nan_frac - profile_.nan_cliff_thresh) /
              std::max(1.0e-3, 1.0 - profile_.nan_cliff_thresh);
          cliff_margin = std::max(cliff_margin, std::clamp(scaled, 0.0, 1.0));
        }
      }

      double trav = 0.0;
      bool low_overhang = false;
      if (has_ceil) {
        const float ceil_z = map.at(idx_ceil, gx, gy);
        if (std::isfinite(ceil_z) &&
            (static_cast<double>(ceil_z - h_center) < profile_.min_head_clearance_m)) {
          low_overhang = true;
        }
      }
      const bool hard_lethal = low_overhang || (slope_rad > profile_.lethal_slope_rad) ||
                               (roughness_m > profile_.lethal_roughness_m) ||
                               (step_h > profile_.lethal_step_m) || (cliff_margin >= 0.99);
      if (!hard_lethal) {
        const double c_slope = profile_.weight_slope * (slope_rad / profile_.max_slope_rad);
        const double c_rough = profile_.weight_roughness * (roughness_m / profile_.max_roughness_m);
        const double c_step = profile_.weight_step * (step_h / profile_.max_step_m);
        const double c_cliff = profile_.weight_cliff * cliff_margin;
        trav = std::clamp(1.0 - c_slope - c_rough - c_step - c_cliff, 0.0, 1.0);
      }

      map.at(idx_nx, gx, gy) = static_cast<float>(normal.x());
      map.at(idx_ny, gx, gy) = static_cast<float>(normal.y());
      map.at(idx_nz, gx, gy) = static_cast<float>(normal.z());
      map.at(idx_slope, gx, gy) = static_cast<float>(slope_rad);
      map.at(idx_rough, gx, gy) = static_cast<float>(roughness_m);
      map.at(idx_step, gx, gy) = static_cast<float>(step_h);
      map.at(idx_cliff, gx, gy) = static_cast<float>(cliff_margin);
      map.at(idx_trav, gx, gy) = static_cast<float>(trav);
    }
  }

  // Pass 2: Foothold scoring with stair-edge / cliff-edge erosion using contiguous padded buffers
  std::vector<float> trav_pad(static_cast<std::size_t>(pad_w) * static_cast<std::size_t>(pad_h),
                              TerrainMap::kNaN);
  std::vector<float> raw_trav;
  map.copyLayerRowMajor(idx_trav, raw_trav);
  for (int gy = 0; gy < ny_cells; ++gy) {
    std::copy_n(raw_trav.data() + static_cast<std::size_t>(gy) * static_cast<std::size_t>(nx_cells),
                nx_cells,
                trav_pad.data() + static_cast<std::size_t>(gy + pad) * static_cast<std::size_t>(pad_w) +
                    pad);
  }

#ifdef _OPENMP
#pragma omp parallel for schedule(static) num_threads(n_threads)
#endif
  for (int gy = 0; gy < ny_cells; ++gy) {
    const int py_c = gy + pad;
    for (int gx = 0; gx < nx_cells; ++gx) {
      const int px_c = gx + pad;
      const float trav_c = trav_pad[static_cast<std::size_t>(py_c) * pad_w + px_c];
      if (!std::isfinite(trav_c)) {
        map.at(idx_foot, gx, gy) = TerrainMap::kNaN;
        continue;
      }
      const float h_c = elev_pad[static_cast<std::size_t>(py_c) * pad_w + px_c];
      const float slope_c = map.at(idx_slope, gx, gy);
      if (trav_c <= 0.05F || slope_c > static_cast<float>(profile_.foothold_max_slope_rad)) {
        map.at(idx_foot, gx, gy) = 0.0F;
        continue;
      }

      double wx = 0.0, wy = 0.0;
      map.gridToWorld(gx, gy, wx, wy);
      const double dist_r2 = (wx - robot_x) * (wx - robot_x) + (wy - robot_y) * (wy - robot_y);
      const bool check_nan_edge = (dist_r2 >= blind_r2) && (dist_r2 <= active_cliff_r2);

      bool near_unsafe_edge = false;
      for (const auto& [dx, dy] : erosion_offsets) {
        const int sx = gx + dx;
        const int sy = gy + dy;
        if (sx < 0 || sx >= nx_cells || sy < 0 || sy >= ny_cells) {
          continue;
        }
        const std::size_t pidx = static_cast<std::size_t>(py_c + dy) * pad_w + (px_c + dx);
        const float h_n = elev_pad[pidx];
        const float t_n = trav_pad[pidx];
        if (!std::isfinite(h_n) || !std::isfinite(t_n)) {
          if (check_nan_edge) {
            near_unsafe_edge = true;
            break;
          }
          continue;
        }
        if (t_n <= 0.05F ||
            std::abs(h_n - h_c) > static_cast<float>(profile_.foothold_edge_step_m)) {
          near_unsafe_edge = true;
          break;
        }
      }

      map.at(idx_foot, gx, gy) = near_unsafe_edge ? 0.0F : trav_c;
    }
  }
}

}  // namespace terrain_elevation_mapping
