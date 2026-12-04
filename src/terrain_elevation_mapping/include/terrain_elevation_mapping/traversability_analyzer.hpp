#pragma once

#include <string>
#include <utility>
#include <vector>

#include "terrain_elevation_mapping/terrain_map.hpp"

namespace terrain_elevation_mapping {

struct RobotTerrainProfile {
  std::string name{"unitree_g1"};

  // PCA & geometric window radii [m]
  double pca_radius_m{0.14};
  double step_radius_m{0.10};
  double cliff_radius_m{0.18};
  double edge_erosion_m{0.05};

  // Traversability thresholds
  double max_slope_rad{15.0 * M_PI / 180.0};
  double lethal_slope_rad{22.0 * M_PI / 180.0};
  double max_roughness_m{0.035};
  double lethal_roughness_m{0.065};
  double max_step_m{0.16};
  double lethal_step_m{0.22};
  double drop_cliff_m{0.20};
  double nan_cliff_thresh{0.40};
  double blind_zone_radius_m{0.35};
  double min_head_clearance_m{1.35};

  // Foothold edge-erosion thresholds
  double foothold_edge_step_m{0.06};
  double foothold_max_slope_rad{18.0 * M_PI / 180.0};

  // Traversability score weights
  double weight_slope{0.35};
  double weight_roughness{0.25};
  double weight_step{0.30};
  double weight_cliff{0.50};

  static RobotTerrainProfile unitreeG1() {
    RobotTerrainProfile p;
    p.name = "unitree_g1";
    p.pca_radius_m = 0.14;
    p.step_radius_m = 0.10;
    p.cliff_radius_m = 0.18;
    p.edge_erosion_m = 0.05;
    p.max_slope_rad = 15.0 * M_PI / 180.0;
    p.lethal_slope_rad = 22.0 * M_PI / 180.0;
    p.max_roughness_m = 0.035;
    p.lethal_roughness_m = 0.065;
    p.max_step_m = 0.16;
    p.lethal_step_m = 0.22;
    p.drop_cliff_m = 0.20;
    p.foothold_edge_step_m = 0.06;
    p.foothold_max_slope_rad = 18.0 * M_PI / 180.0;
    p.min_head_clearance_m = 1.35;
    return p;
  }

  static RobotTerrainProfile unitreeGo2() {
    RobotTerrainProfile p;
    p.name = "unitree_go2";
    p.pca_radius_m = 0.12;
    p.step_radius_m = 0.10;
    p.cliff_radius_m = 0.16;
    p.edge_erosion_m = 0.025;
    p.max_slope_rad = 30.0 * M_PI / 180.0;
    p.lethal_slope_rad = 38.0 * M_PI / 180.0;
    p.max_roughness_m = 0.05;
    p.lethal_roughness_m = 0.09;
    p.max_step_m = 0.25;
    p.lethal_step_m = 0.35;
    p.drop_cliff_m = 0.30;
    p.foothold_edge_step_m = 0.09;
    p.foothold_max_slope_rad = 32.0 * M_PI / 180.0;
    p.min_head_clearance_m = 0.55;
    return p;
  }
};

class TraversabilityAnalyzer {
 public:
  explicit TraversabilityAnalyzer(const RobotTerrainProfile& profile = RobotTerrainProfile::unitreeG1());

  void setProfile(const RobotTerrainProfile& profile) { profile_ = profile; }
  const RobotTerrainProfile& profile() const { return profile_; }

  /// Computes normals, slope, roughness, step_height, cliff_margin, traversability_base, foothold_score.
  void analyze(TerrainMap& map,
               double robot_x,
               double robot_y,
               double active_sensor_radius_m = 4.0) const;

 private:
  static std::vector<std::pair<int, int>> buildDiskOffsets(double radius_m, double resolution_m);

  RobotTerrainProfile profile_;
};

}  // namespace terrain_elevation_mapping
