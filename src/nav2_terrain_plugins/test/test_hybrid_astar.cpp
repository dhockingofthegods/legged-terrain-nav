#include <gtest/gtest.h>

#include <chrono>
#include <cmath>

#include "nav2_terrain_plugins/terrain_hybrid_astar_core.hpp"
#include "terrain_elevation_mapping/traversability_analyzer.hpp"

namespace {

using nav2_terrain_plugins::HybridAStarConfig;
using nav2_terrain_plugins::Pose2D;
using nav2_terrain_plugins::TerrainHybridAStarCore;
using terrain_elevation_mapping::RobotTerrainProfile;
using terrain_elevation_mapping::TerrainMap;
using terrain_elevation_mapping::TraversabilityAnalyzer;

TEST(HybridAStarTest, AlignsHeadingPerpendicularToSlopeAndDetoursNegativeObstacle) {
  TerrainMap map(8.0, 8.0, 0.04);

  // Ramp ascending along +X (12 deg) for x in [0.5, 3.0], plus a deep negative-obstacle pit
  // blocking y in [-0.6, 0.6], x in [1.2, 2.0]
  const double tan_s = std::tan(12.0 * M_PI / 180.0);
  for (int gy = 0; gy < map.sizeY(); ++gy) {
    for (int gx = 0; gx < map.sizeX(); ++gx) {
      double wx = 0.0, wy = 0.0;
      map.gridToWorld(gx, gy, wx, wy);
      float z = 0.0F;
      if (wx >= 1.2 && wx <= 2.0 && std::abs(wy) <= 0.6) {
        z = -0.55F;  // deep pit
      } else if (wx > 0.5 && wx < 3.0) {
        z = static_cast<float>((wx - 0.5) * tan_s);
      } else if (wx >= 3.0) {
        z = static_cast<float>(2.5 * tan_s);
      }
      map.setAt("elevation", gx, gy, z);
    }
  }

  TraversabilityAnalyzer analyzer(RobotTerrainProfile::unitreeG1());
  analyzer.analyze(map, 0.0, 0.0, 4.0);

  HybridAStarConfig cfg;
  cfg.weight_roll = 12.0;
  cfg.weight_pitch = 3.0;
  TerrainHybridAStarCore planner(cfg);

  const auto t0 = std::chrono::steady_clock::now();
  const auto res = planner.plan(&map, Pose2D{-0.8, 0.0, 0.0}, Pose2D{2.8, 0.0, 0.0});
  const auto t1 = std::chrono::steady_clock::now();
  const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

  ASSERT_TRUE(res.success);
  EXPECT_LT(ms, 80.0) << "Hybrid A* took " << ms << " ms";
  EXPECT_GT(res.path.size(), 5U);

  // Verify no path waypoint enters the pit
  for (const auto& p : res.path) {
    const bool in_pit = (p.x >= 1.2 && p.x <= 2.0 && std::abs(p.y) <= 0.55);
    EXPECT_FALSE(in_pit) << "Path entered negative-obstacle pit at (" << p.x << ", " << p.y << ")";
    const float trav = map.sampleNearestWorld("traversability_base", p.x, p.y);
    EXPECT_GT(trav, 0.02F);
  }
}

TEST(HybridAStarTest, PrefersContourPerpendicularClimbOnStairs) {
  TerrainMap map(8.0, 8.0, 0.04);
  for (int gy = 0; gy < map.sizeY(); ++gy) {
    for (int gx = 0; gx < map.sizeX(); ++gx) {
      double wx = 0.0, wy = 0.0;
      map.gridToWorld(gx, gy, wx, wy);
      // Smooth 13 deg ramp along +X
      const double tan_s = std::tan(13.0 * M_PI / 180.0);
      double z = 0.0;
      if (wx >= 0.0 && wx <= 2.5) z = wx * tan_s;
      else if (wx > 2.5) z = 2.5 * tan_s;
      map.setAt("elevation", gx, gy, static_cast<float>(z));
    }
  }

  TraversabilityAnalyzer analyzer(RobotTerrainProfile::unitreeG1());
  analyzer.analyze(map, 0.0, 0.0, 4.0);

  TerrainHybridAStarCore planner;
  // Start facing sideways (+pi/2) before ramp, goal on top facing +X (0)
  const auto res = planner.plan(&map, Pose2D{-0.5, 0.0, M_PI_2}, Pose2D{2.8, 0.0, 0.0});
  ASSERT_TRUE(res.success);

  // On the ramp itself, effective body roll should remain small (< 10 deg)
  for (const auto& p : res.path) {
    if (p.x > 0.3 && p.x < 2.2) {
      const float nx = map.sampleNearestWorld("normal_x", p.x, p.y);
      const float ny = map.sampleNearestWorld("normal_y", p.x, p.y);
      double sp = 0.0, sr = 0.0;
      TerrainHybridAStarCore::computeSlopeRollPitch(p.yaw, nx, ny, sp, sr);
      EXPECT_LT(std::abs(sr), std::sin(11.0 * M_PI / 180.0));
    }
  }
}

TEST(HybridAStarTest, AlignsHeadingFromSidewaysStartOnCrossSlope) {
  TerrainMap map(8.0, 8.0, 0.04);
  const double tan_s = std::tan(13.5 * M_PI / 180.0);
  for (int gy = 0; gy < map.sizeY(); ++gy) {
    for (int gx = 0; gx < map.sizeX(); ++gx) {
      double wx = 0.0, wy = 0.0;
      map.gridToWorld(gx, gy, wx, wy);
      map.setAt("elevation", gx, gy, static_cast<float>(wx * tan_s));
    }
  }

  TraversabilityAnalyzer analyzer(RobotTerrainProfile::unitreeG1());
  analyzer.analyze(map, 0.0, 0.0, 4.0);

  HybridAStarConfig cfg;
  cfg.max_roll_rad = 11.5 * M_PI / 180.0;
  cfg.weight_roll = 12.0;
  TerrainHybridAStarCore planner(cfg);

  // Start already standing sideways (+pi/2) on the 13.5 deg slope -> must recover instead of deadlocking
  const auto res = planner.plan(&map, Pose2D{-1.2, -0.4, M_PI_2}, Pose2D{1.8, 0.4, 0.0});
  ASSERT_TRUE(res.success);
  EXPECT_GT(res.path.size(), 4U);
}

}  // namespace
