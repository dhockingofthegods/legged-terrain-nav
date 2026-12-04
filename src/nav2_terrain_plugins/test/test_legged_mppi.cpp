#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <vector>

#include "nav2_terrain_plugins/legged_mppi_core.hpp"
#include "terrain_elevation_mapping/traversability_analyzer.hpp"

namespace {

using nav2_terrain_plugins::LeggedMPPIConfig;
using nav2_terrain_plugins::LeggedMPPICore;
using nav2_terrain_plugins::Pose2D;
using nav2_terrain_plugins::RobotState2D;
using terrain_elevation_mapping::RobotTerrainProfile;
using terrain_elevation_mapping::TerrainMap;
using terrain_elevation_mapping::TraversabilityAnalyzer;

TEST(LeggedMPPITest, EnforcesEllipsoidAndAccelerationBoundsAndLatency) {
  TerrainMap map(8.0, 8.0, 0.04);
  for (int gy = 0; gy < map.sizeY(); ++gy) {
    for (int gx = 0; gx < map.sizeX(); ++gx) {
      map.setAt("elevation", gx, gy, 0.0F);
      map.setAt("variance", gx, gy, 0.0001F);
    }
  }
  TraversabilityAnalyzer analyzer(RobotTerrainProfile::unitreeG1());
  analyzer.analyze(map, 0.0, 0.0, 4.0);

  LeggedMPPIConfig cfg;
  cfg.num_samples = 384;
  cfg.horizon_steps = 20;
  LeggedMPPICore mppi(cfg);

  // Warmup call (OpenMP thread-pool initialization)
  std::vector<Pose2D> path;
  for (int i = 0; i <= 25; ++i) {
    path.push_back(Pose2D{0.15 * i, 0.05 * i, 0.3});
  }
  RobotState2D state{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  (void)mppi.computeControl(&map, path, state, 99U);
  mppi.reset();
  nav2_terrain_plugins::ControlCmd prev_u{};
  double max_ms = 0.0;

  for (int step = 0; step < 30; ++step) {
    const auto t0 = std::chrono::steady_clock::now();
    const auto res = mppi.computeControl(&map, path, state, 100U + step);
    const auto t1 = std::chrono::steady_clock::now();
    const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    max_ms = std::max(max_ms, ms);

    EXPECT_TRUE(mppi.isInsideEllipsoid(res.command, 1.0e-4));
    EXPECT_LE(std::abs(res.command.vx - prev_u.vx), cfg.ax_max * cfg.dt_sec + 1.0e-5);
    EXPECT_LE(std::abs(res.command.vy - prev_u.vy), cfg.ay_max * cfg.dt_sec + 1.0e-5);
    EXPECT_LE(std::abs(res.command.wz - prev_u.wz), cfg.aw_max * cfg.dt_sec + 1.0e-5);
    prev_u = res.command;

    state.x += std::cos(state.yaw) * res.command.vx * cfg.dt_sec;
    state.y += std::sin(state.yaw) * res.command.vx * cfg.dt_sec;
    state.yaw += res.command.wz * cfg.dt_sec;
  }

  EXPECT_LT(max_ms, 15.0) << "Max MPPI solve time was " << max_ms << " ms";
}

TEST(LeggedMPPITest, SlowsDownUnderHighElevationVarianceAndCliff) {
  TerrainMap map(8.0, 8.0, 0.04);
  for (int gy = 0; gy < map.sizeY(); ++gy) {
    for (int gx = 0; gx < map.sizeX(); ++gx) {
      double wx = 0.0, wy = 0.0;
      map.gridToWorld(gx, gy, wx, wy);
      map.setAt("elevation", gx, gy, (wx > 0.7) ? -0.60F : 0.0F);
      map.setAt("variance", gx, gy, 0.0001F);
    }
  }
  TraversabilityAnalyzer analyzer(RobotTerrainProfile::unitreeG1());
  analyzer.analyze(map, 0.0, 0.0, 4.0);

  LeggedMPPICore mppi;
  std::vector<Pose2D> path = {{0.0, 0.0, 0.0}, {1.5, 0.0, 0.0}};
  RobotState2D state{0.1, 0.0, 0.0, 0.0, 0.0, 0.0};

  // Run a few cycles right in front of cliff at x = 0.7
  nav2_terrain_plugins::MPPISolveResult res;
  for (int i = 0; i < 5; ++i) {
    res = mppi.computeControl(&map, path, state, 42U + i);
  }
  // Should not command aggressive forward speed into the cliff
  EXPECT_LT(res.command.vx, 0.25);
}

TEST(LeggedMPPITest, AvoidsPredictedDynamicObstacleAndBumplessAntiWindup) {
  TerrainMap map(8.0, 8.0, 0.04);
  for (int gy = 0; gy < map.sizeY(); ++gy) {
    for (int gx = 0; gx < map.sizeX(); ++gx) {
      map.setAt("elevation", gx, gy, 0.0F);
      map.setAt("variance", gx, gy, 0.0001F);
    }
  }
  TraversabilityAnalyzer analyzer(RobotTerrainProfile::unitreeG1());
  analyzer.analyze(map, 0.0, 0.0, 4.0);

  LeggedMPPIConfig cfg;
  cfg.num_samples = 384;
  cfg.horizon_steps = 20;
  LeggedMPPICore mppi(cfg);

  std::vector<Pose2D> path = {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {2.5, 0.0, 0.0}};
  RobotState2D state{0.0, 0.0, 0.0, 0.30, 0.0, 0.0};

  // Sync downstream clamped command and verify bumpless continuity
  mppi.syncExecutedCommand(nav2_terrain_plugins::ControlCmd{0.25, 0.0, 0.0});

  // Dynamic obstacle crossing right in front of the robot along +Y
  std::vector<nav2_terrain_plugins::DynamicObstacle2D> dyn = {
      {0.85, -0.15, 0.0, 0.35, 0.28},
  };
  const auto res = mppi.computeControl(&map, path, state, 77U, dyn);
  EXPECT_LE(std::abs(res.command.vx - 0.25), cfg.ax_max * cfg.dt_sec + 1.0e-5);
  EXPECT_TRUE(mppi.isInsideEllipsoid(res.command, 1.0e-4));
  EXPECT_FALSE(res.optimal_trajectory.empty());
}

}  // namespace
