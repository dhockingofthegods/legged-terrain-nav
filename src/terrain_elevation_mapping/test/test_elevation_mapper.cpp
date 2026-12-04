#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "terrain_elevation_mapping/elevation_mapper.hpp"

namespace {

using terrain_elevation_mapping::ElevationMapper;
using terrain_elevation_mapping::ElevationMapperConfig;
using terrain_elevation_mapping::PoseUncertainty;
using terrain_elevation_mapping::SensorPoint;
using terrain_elevation_mapping::TerrainMap;

TEST(ElevationMapperTest, CircularBufferMovePreservesDataAndClearsNewStrips) {
  TerrainMap map(4.0, 4.0, 0.2);
  map.setAt("elevation", 10, 10, 1.25F);
  double wx = 0.0, wy = 0.0;
  map.gridToWorld(10, 10, wx, wy);

  map.move(1.0, -0.6);
  const float sampled = map.sampleNearestWorld("elevation", wx, wy);
  EXPECT_TRUE(std::isfinite(sampled));
  EXPECT_NEAR(sampled, 1.25F, 1.0e-5F);

  // Newly exposed right strip (x near center + 1.9 m) must be NaN
  const float fresh = map.sampleNearestWorld("elevation", map.centerX() + 1.85, map.centerY());
  EXPECT_FALSE(std::isfinite(fresh));
}

TEST(ElevationMapperTest, KalmanFusionAndOutlierVsNewObstacle) {
  ElevationMapperConfig cfg;
  cfg.enable_visibility_cleanup = false;
  cfg.new_obstacle_confirm_hits = 3;
  cfg.mahalanobis_thresh = 3.0;
  ElevationMapper mapper(cfg);

  const Eigen::Vector3d sensor_origin(0.0, 0.0, 1.0);
  const Eigen::Vector3d robot_pos(0.0, 0.0, 0.75);
  PoseUncertainty cov{1.0e-5, 1.0e-5, 1.0e-5};

  // Initialize flat cell at z = 0.0
  mapper.integrateRgbdCloud({SensorPoint{1.2F, 0.2F, 0.0F}}, sensor_origin, robot_pos, cov, 0.05);
  EXPECT_NEAR(mapper.map().sampleNearestWorld("elevation", 1.2, 0.2), 0.0F, 1.0e-4F);

  // Single positive outlier (+0.4 m) must NOT jump immediately
  mapper.integrateRgbdCloud({SensorPoint{1.2F, 0.2F, 0.40F}}, sensor_origin, robot_pos, cov, 0.05);
  EXPECT_NEAR(mapper.map().sampleNearestWorld("elevation", 1.2, 0.2), 0.0F, 0.05F);

  // Two more consistent hits -> confirmed as new obstacle at 0.40 m
  mapper.integrateRgbdCloud({SensorPoint{1.2F, 0.2F, 0.40F}}, sensor_origin, robot_pos, cov, 0.05);
  mapper.integrateRgbdCloud({SensorPoint{1.2F, 0.2F, 0.40F}}, sensor_origin, robot_pos, cov, 0.05);
  EXPECT_NEAR(mapper.map().sampleNearestWorld("elevation", 1.2, 0.2), 0.40F, 0.02F);
}

TEST(ElevationMapperTest, StanceFootZDriftCompensation) {
  ElevationMapperConfig cfg;
  cfg.enable_visibility_cleanup = false;
  cfg.stance_z_alpha = 1.0;
  ElevationMapper mapper(cfg);

  const Eigen::Vector3d sensor_origin(0.0, 0.0, 1.0);
  const Eigen::Vector3d robot_pos(0.0, 0.0, 0.75);
  PoseUncertainty cov{1.0e-5, 1.0e-5, 1.0e-5};

  // Drifted observations (+6 cm above true floor/stair)
  std::vector<SensorPoint> pts = {
      {0.52F, 0.12F, 0.06F},   // under stance foot (true z = 0.0)
      {1.22F, 0.12F, 0.20F},   // stair tread (true z = 0.14)
  };
  mapper.integrateRgbdCloud(pts, sensor_origin, robot_pos, cov, 0.05);
  const double dz = mapper.applyStanceFootZCompensation(0.52, 0.12, 0.0);
  EXPECT_NEAR(dz, -0.06, 1.0e-4);
  EXPECT_NEAR(mapper.map().sampleNearestWorld("elevation", 1.22, 0.12), 0.14F, 0.005F);
}

TEST(ElevationMapperTest, RaycastingVisibilityCleanupRemovesDynamicObstacle) {
  ElevationMapperConfig cfg;
  cfg.enable_visibility_cleanup = true;
  cfg.visibility_clear_confirm_rays = 2;
  cfg.visibility_ray_stride = 1;
  cfg.visibility_clearance_m = 0.08;
  ElevationMapper mapper(cfg);

  const Eigen::Vector3d sensor_origin(0.0, 0.0, 1.0);
  const Eigen::Vector3d robot_pos(0.0, 0.0, 0.75);
  PoseUncertainty cov{1.0e-5, 1.0e-5, 1.0e-5};

  // Place a dynamic box at (1.5, 0.0, 0.65)
  mapper.integrateLidarCloud({SensorPoint{1.5F, 0.0F, 0.65F}}, sensor_origin, robot_pos, cov, 0.05);
  EXPECT_TRUE(std::isfinite(mapper.map().sampleNearestWorld("elevation", 1.5, 0.0)));

  // Box moves away; sensor now sees wall/floor behind at (3.0, 0.0, 0.0)
  // Ray at x=1.5 has z_ray = 0.50 < 0.65 - 0.08 = 0.57 -> cleared after 2 frames
  for (int k = 0; k < 2; ++k) {
    mapper.integrateLidarCloud({SensorPoint{3.0F, 0.0F, 0.0F}}, sensor_origin, robot_pos, cov, 0.05);
  }
  EXPECT_FALSE(std::isfinite(mapper.map().sampleNearestWorld("elevation", 1.5, 0.0)));
  EXPECT_TRUE(std::isfinite(mapper.map().sampleNearestWorld("elevation", 3.0, 0.0)));
}

TEST(ElevationMapperTest, OverhangCeilingPreservesGroundElevation) {
  ElevationMapperConfig cfg;
  cfg.enable_visibility_cleanup = false;
  cfg.enable_overhang_clearance = true;
  cfg.overhang_min_gap_m = 0.75;
  cfg.max_height_above_robot_m = 2.5;
  ElevationMapper mapper(cfg);

  const Eigen::Vector3d sensor_origin(0.0, 0.0, 1.0);
  const Eigen::Vector3d robot_pos(0.0, 0.0, 0.75);
  PoseUncertainty cov{1.0e-5, 1.0e-5, 1.0e-5};

  // Floor at z = 0.0, then overhead bridge at z = 1.25 m (>= 0.75 m above floor)
  mapper.integrateLidarCloud({SensorPoint{1.5F, 0.0F, 0.0F}}, sensor_origin, robot_pos, cov, 0.05);
  mapper.integrateLidarCloud({SensorPoint{1.5F, 0.0F, 1.25F}}, sensor_origin, robot_pos, cov, 0.05);

  EXPECT_NEAR(mapper.map().sampleNearestWorld("elevation", 1.5, 0.0), 0.0F, 1.0e-3F);
  EXPECT_NEAR(mapper.map().sampleNearestWorld("ceiling_elevation", 1.5, 0.0), 1.25F, 1.0e-3F);

  // Stance-foot Z-drift compensation shifts both elevation and ceiling_elevation consistently
  mapper.map().shiftElevation(-0.05F);
  EXPECT_NEAR(mapper.map().sampleNearestWorld("elevation", 1.5, 0.0), -0.05F, 1.0e-3F);
  EXPECT_NEAR(mapper.map().sampleNearestWorld("ceiling_elevation", 1.5, 0.0), 1.20F, 1.0e-3F);
}

TEST(ElevationMapperTest, PoseCovarianceInflatesCellVariance) {
  ElevationMapperConfig cfg;
  cfg.enable_visibility_cleanup = false;
  ElevationMapper mapper_low(cfg);
  ElevationMapper mapper_high(cfg);

  const Eigen::Vector3d sensor_origin(0.0, 0.0, 1.0);
  const Eigen::Vector3d robot_pos(0.0, 0.0, 0.75);
  PoseUncertainty cov_low{1.0e-5, 1.0e-5, 1.0e-5};
  PoseUncertainty cov_high{2.5e-2, 1.0e-2, 1.0e-2};

  mapper_low.integrateLidarCloud({SensorPoint{2.0F, 0.5F, 0.1F}}, sensor_origin, robot_pos, cov_low, 0.05);
  mapper_high.integrateLidarCloud({SensorPoint{2.0F, 0.5F, 0.1F}}, sensor_origin, robot_pos, cov_high, 0.05);

  const float var_low = mapper_low.map().sampleNearestWorld("variance", 2.0, 0.5);
  const float var_high = mapper_high.map().sampleNearestWorld("variance", 2.0, 0.5);
  EXPECT_GT(var_high, 10.0F * var_low);
}

}  // namespace
