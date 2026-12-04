#pragma once

#include <array>
#include <cmath>
#include <vector>

#include "nav2_terrain_plugins/terrain_hybrid_astar_core.hpp"
#include "terrain_elevation_mapping/terrain_map.hpp"

namespace nav2_terrain_plugins {

struct ControlCmd {
  double vx{0.0};
  double vy{0.0};
  double wz{0.0};
};

struct RobotState2D {
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double vx{0.0};
  double vy{0.0};
  double wz{0.0};
};

struct DynamicObstacle2D {
  double x{0.0};
  double y{0.0};
  double vx{0.0};
  double vy{0.0};
  double radius{0.25};
};

struct LeggedMPPIConfig {
  int num_samples{384};
  int horizon_steps{20};
  double dt_sec{0.1};
  double temperature{1.2};

  // Asymmetric velocity bounds (coupled ellipsoid)
  double vx_max_fwd{0.70};
  double vx_max_rev{0.25};
  double vy_max{0.25};
  double wz_max{0.90};

  // Acceleration limits
  double ax_max{1.2};
  double ay_max{0.8};
  double aw_max{1.8};

  // Sampling std-dev
  double noise_vx{0.18};
  double noise_vy{0.08};
  double noise_wz{0.28};

  // Robot geometry & safety
  double robot_half_width_m{0.16};
  double max_roll_rad{16.0 * M_PI / 180.0};
  double lethal_traversability_thresh{0.02};
  double lookahead_dist_m{0.65};
  double nominal_speed_mps{0.45};
  double variance_speed_decay{12.0};
  double min_terrain_speed_scale{0.25};

  // Critic weights
  double weight_path_align{28.0};
  double weight_heading_align{10.0};
  double weight_goal{24.0};
  double weight_traversability{45.0};
  double weight_lethal{6000.0};
  double weight_unknown{15.0};
  double weight_slope_roll{80.0};
  double weight_speed_mod{14.0};
  double weight_jerk{3.5};
  double weight_sidestep{2.0};
};

struct MPPISolveResult {
  ControlCmd command{};
  std::vector<Pose2D> optimal_trajectory;
  std::vector<std::vector<Pose2D>> sample_trajectories;
  double min_cost{0.0};
  bool emergency_stop_recommended{false};
};

class LeggedMPPICore {
 public:
  explicit LeggedMPPICore(const LeggedMPPIConfig& config = LeggedMPPIConfig{});

  void reset();
  void setConfig(const LeggedMPPIConfig& config);
  const LeggedMPPIConfig& config() const { return config_; }

  void setSpeedLimit(double max_speed_mps);

  /// Bumpless anti-windup sync from downstream safety filter (/cmd_vel_safe).
  void syncExecutedCommand(const ControlCmd& actual_cmd);

  ControlCmd projectConstraints(const ControlCmd& cand, const ControlCmd& prev) const;
  bool isInsideEllipsoid(const ControlCmd& u, double tol = 1.0e-6) const;

  MPPISolveResult computeControl(
      const terrain_elevation_mapping::TerrainMap* map,
      const std::vector<Pose2D>& global_path,
      const RobotState2D& state,
      unsigned int seed = 42U,
      const std::vector<DynamicObstacle2D>& dynamic_obstacles = {});

 private:
  void allocateBuffers();

  LeggedMPPIConfig config_;
  double active_speed_limit_{-1.0};
  ControlCmd prev_cmd_{};
  ControlCmd prev_prev_cmd_{};
  std::vector<ControlCmd> nominal_seq_;
  std::vector<ControlCmd> sampled_controls_;
  std::vector<double> rollout_costs_;
  std::vector<bool> rollout_lethal_;
  std::vector<double> weights_;
  std::vector<ControlCmd> updated_seq_;
};

}  // namespace nav2_terrain_plugins
