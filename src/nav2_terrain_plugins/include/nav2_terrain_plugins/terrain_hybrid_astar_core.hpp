#pragma once

#include <cmath>
#include <functional>
#include <vector>

#include "terrain_elevation_mapping/terrain_map.hpp"

namespace nav2_terrain_plugins {

struct Pose2D {
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct HybridAStarConfig {
  double planner_resolution_m{0.15};
  int num_heading_bins{16};
  double step_length_m{0.25};
  double sidestep_length_m{0.16};
  double reverse_length_m{0.16};
  double robot_half_width_m{0.16};
  double heuristic_weight{1.8};

  double max_roll_rad{18.0 * M_PI / 180.0};
  double max_inplace_turn_slope_rad{8.0 * M_PI / 180.0};
  double lethal_traversability_thresh{0.02};
  double unknown_traversability_default{0.65};

  double weight_traversability{2.0};
  double weight_pitch{3.0};
  double weight_roll{12.0};
  double weight_sidestep{1.8};
  double weight_reverse{2.5};
  double weight_yaw_change{0.35};

  double goal_xy_tolerance_m{0.25};
  double goal_yaw_tolerance_rad{0.35};
  int max_expansions{25000};
  bool enable_smoothing{true};
};

struct HybridAStarResult {
  bool success{false};
  std::vector<Pose2D> path;
  int expansions{0};
  double total_cost{0.0};
};

class TerrainHybridAStarCore {
 public:
  using ExtraCostFn = std::function<unsigned char(double wx, double wy)>;

  explicit TerrainHybridAStarCore(const HybridAStarConfig& config = HybridAStarConfig{});

  void setConfig(const HybridAStarConfig& config) { config_ = config; }
  const HybridAStarConfig& config() const { return config_; }

  HybridAStarResult plan(const terrain_elevation_mapping::TerrainMap* map,
                         const Pose2D& start,
                         const Pose2D& goal,
                         const ExtraCostFn& extra_cost_fn = nullptr) const;

  static double normalizeAngle(double angle);
  static void computeSlopeRollPitch(double yaw, double nx, double ny,
                                    double& sin_pitch, double& sin_roll);

 private:
  struct CellQuery {
    bool passable{true};
    double traversability{1.0};
    double nx{0.0};
    double ny{0.0};
    double nz{1.0};
    double slope_rad{0.0};
  };

  struct LayerIndices {
    bool valid{false};
    bool has_trav{false};
    bool has_normals{false};
    bool has_slope{false};
    std::size_t trav{0};
    std::size_t nx{0};
    std::size_t ny{0};
    std::size_t nz{0};
    std::size_t slope{0};
  };

  static LayerIndices resolveIndices(const terrain_elevation_mapping::TerrainMap* map);

  CellQuery queryState(const terrain_elevation_mapping::TerrainMap* map,
                       const LayerIndices& idx,
                       double x, double y, double yaw,
                       const ExtraCostFn& extra_cost_fn) const;

  std::vector<Pose2D> smoothPath(const terrain_elevation_mapping::TerrainMap* map,
                                 const LayerIndices& idx,
                                 const std::vector<Pose2D>& raw_path,
                                 const ExtraCostFn& extra_cost_fn) const;

  HybridAStarConfig config_;
};

}  // namespace nav2_terrain_plugins
