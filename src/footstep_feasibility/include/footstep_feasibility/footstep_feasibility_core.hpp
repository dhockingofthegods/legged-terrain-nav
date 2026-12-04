#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include "nav2_terrain_plugins/legged_mppi_core.hpp"
#include "terrain_elevation_mapping/terrain_map.hpp"

namespace footstep_feasibility {

enum class RobotGaitMode : std::uint8_t {
  kBiped2Foot = 0,
  kQuadruped4Foot = 1,
};

struct StanceFootObservation {
  bool valid{false};
  double x{0.0};
  double y{0.0};
  double z{0.0};
  std::uint8_t stance_foot_id{1};  // 0 = LEFT/FL+RR, 1 = RIGHT/FR+RL
};

struct FootstepConfig {
  RobotGaitMode gait_mode{RobotGaitMode::kBiped2Foot};
  double step_period_sec{0.40};
  double hip_half_width_m{0.118};   // Unitree G1 lateral hip offset (Go2: 0.14)
  double hip_half_length_m{0.193};  // Unitree Go2 longitudinal hip offset (ignored for biped)
  double capture_gain_kv{0.20};

  double snap_radius_m{0.14};
  double snap_grid_step_m{0.025};
  double max_reach_m{0.42};
  double min_interfoot_dist_m{0.16};
  double min_foothold_score{0.25};
  double snap_trigger_score{0.40};

  double weight_foothold_score{2.0};
  double weight_snap_dist{8.0};
  double velocity_snap_blend{0.05};

  // Velocity & acceleration limits (aligned with LeggedMPPIConfig)
  double vx_max_fwd{0.72};
  double vx_max_rev{0.25};
  double vy_max{0.25};
  double wz_max{1.00};
  double max_accel_x{1.2};
  double max_accel_y{0.8};
  double max_accel_w{1.8};
  double filter_dt_sec{0.1};

  // Convex CBF-QP safety filter parameters
  bool enable_cbf_qp{true};
  double cbf_alpha{2.5};
  double cbf_safety_margin_m{0.10};
  double cbf_obstacle_scan_radius_m{0.42};

  double base_swing_height_m{0.07};
  double swing_clearance_margin_m{0.04};
  double max_swing_height_m{0.24};
};

struct FootstepTarget {
  std::uint8_t foot_id{0};  // Biped: 0=LEFT, 1=RIGHT | Quadruped: 0=FL, 1=FR, 2=RL, 3=RR
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double yaw{0.0};
  float foothold_score{1.0F};
  float step_height{0.0F};
  bool is_snapped{false};
  bool is_feasible{true};
};

struct TerrainHintOutput {
  float recommended_swing_height{0.08F};
  float step_height_ahead{0.0F};
  float local_slope_rad{0.0F};
  float foothold_confidence{1.0F};
  std::uint8_t recommended_gait{0};  // 0=FLAT, 1=SLOPE, 2=STAIR, 3=CAUTIOUS
};

struct FootstepFilterResult {
  nav2_terrain_plugins::ControlCmd cmd_safe{};
  std::vector<FootstepTarget> steps;
  bool safe_to_proceed{true};
  bool velocity_modulated{false};
  bool cbf_active{false};
  TerrainHintOutput hints{};
};

class FootstepFeasibilityCore {
 public:
  explicit FootstepFeasibilityCore(const FootstepConfig& config = FootstepConfig{});

  void setConfig(const FootstepConfig& config) { config_ = config; }
  const FootstepConfig& config() const { return config_; }

  FootstepFilterResult evaluate(
      const terrain_elevation_mapping::TerrainMap* foothold_map,
      const terrain_elevation_mapping::TerrainMap* base_map,
      const nav2_terrain_plugins::RobotState2D& state,
      const nav2_terrain_plugins::ControlCmd& cmd_raw,
      std::uint8_t next_swing_foot = 0,
      const StanceFootObservation& stance_obs = StanceFootObservation{},
      const nav2_terrain_plugins::ControlCmd* prev_safe_cmd = nullptr) const;

 private:
  struct LinearConstraint {
    double ax{0.0};
    double ay{0.0};
    double az{0.0};
    double b{0.0};
  };

  FootstepTarget projectAndSnapStep(const terrain_elevation_mapping::TerrainMap* primary_map,
                                    const terrain_elevation_mapping::TerrainMap* fallback_map,
                                    double base_x, double base_y, double base_yaw,
                                    double vx_est_body, double vy_est_body,
                                    const nav2_terrain_plugins::ControlCmd& cmd,
                                    std::uint8_t foot_id,
                                    double other_foot_x, double other_foot_y,
                                    double hip_x_offset_m = 0.0,
                                    double hip_y_offset_m = 0.0,
                                    bool override_hip_y = false) const;

  void collectCbfConstraints(const terrain_elevation_mapping::TerrainMap* foothold_map,
                             const terrain_elevation_mapping::TerrainMap* base_map,
                             double hip_x, double hip_y, double base_yaw,
                             double ref_foot_x, double ref_foot_y,
                             std::vector<LinearConstraint>& constraints) const;

  nav2_terrain_plugins::ControlCmd solveCbfQp(
      const nav2_terrain_plugins::ControlCmd& cmd_nom,
      const nav2_terrain_plugins::ControlCmd& cmd_prev,
      bool enforce_accel_bounds,
      const std::vector<LinearConstraint>& constraints,
      bool& cbf_triggered) const;

  nav2_terrain_plugins::ControlCmd projectBoxAndEllipsoid(
      const nav2_terrain_plugins::ControlCmd& cand,
      const nav2_terrain_plugins::ControlCmd& cmd_prev,
      bool enforce_accel_bounds) const;

  void sampleTerrainAt(const terrain_elevation_mapping::TerrainMap* primary_map,
                       const terrain_elevation_mapping::TerrainMap* fallback_map,
                       double wx, double wy,
                       float& score_out, float& elev_out, float& step_out) const;

  FootstepConfig config_;
};

}  // namespace footstep_feasibility
