#include <gtest/gtest.h>

#include <chrono>
#include <cmath>

#include "terrain_elevation_mapping/traversability_analyzer.hpp"

namespace {

using terrain_elevation_mapping::RobotTerrainProfile;
using terrain_elevation_mapping::TerrainMap;
using terrain_elevation_mapping::TraversabilityAnalyzer;

TEST(TraversabilityAnalyzerTest, PcaSlopeAccuracyOnSyntheticRamp) {
  TerrainMap map(4.0, 4.0, 0.04);
  const double slope_rad = 15.0 * M_PI / 180.0;
  const double tan_s = std::tan(slope_rad);

  for (int gy = 0; gy < map.sizeY(); ++gy) {
    for (int gx = 0; gx < map.sizeX(); ++gx) {
      double wx = 0.0, wy = 0.0;
      map.gridToWorld(gx, gy, wx, wy);
      map.setAt("elevation", gx, gy, static_cast<float>(wx * tan_s));
    }
  }

  TraversabilityAnalyzer analyzer(RobotTerrainProfile::unitreeG1());
  analyzer.analyze(map, 0.0, 0.0, 3.0);

  const float est_slope = map.sampleNearestWorld("slope", 0.0, 0.0);
  const float nx = map.sampleNearestWorld("normal_x", 0.0, 0.0);
  const float nz = map.sampleNearestWorld("normal_z", 0.0, 0.0);
  EXPECT_NEAR(est_slope, static_cast<float>(slope_rad), 0.02F);
  EXPECT_NEAR(nx, static_cast<float>(-std::sin(slope_rad)), 0.02F);
  EXPECT_NEAR(nz, static_cast<float>(std::cos(slope_rad)), 0.02F);
}

TEST(TraversabilityAnalyzerTest, StairEdgeErosionAndNegativeObstacleCliff) {
  TerrainMap map(6.0, 6.0, 0.04);
  for (int gy = 0; gy < map.sizeY(); ++gy) {
    for (int gx = 0; gx < map.sizeX(); ++gx) {
      double wx = 0.0, wy = 0.0;
      map.gridToWorld(gx, gy, wx, wy);
      // Stair step at x = 1.0 (0.0 -> 0.14 m), and deep 0.5m cliff for x > 2.2
      if (wx > 2.2) {
        map.setAt("elevation", gx, gy, -0.50F);
      } else if (wx >= 1.0) {
        map.setAt("elevation", gx, gy, 0.14F);
      } else {
        map.setAt("elevation", gx, gy, 0.0F);
      }
    }
  }

  TraversabilityAnalyzer analyzer(RobotTerrainProfile::unitreeG1());
  analyzer.analyze(map, 0.0, 0.0, 3.5);

  // Middle of flat area has high foothold score
  EXPECT_GT(map.sampleNearestWorld("foothold_score", 0.4, 0.0), 0.85F);

  // Right on stair edge (x=1.02) foothold score must be eroded to 0
  EXPECT_FLOAT_EQ(map.sampleNearestWorld("foothold_score", 1.02, 0.0), 0.0F);

  // Middle of stair tread (x=1.40) is safe for foothold
  EXPECT_GT(map.sampleNearestWorld("foothold_score", 1.40, 0.0), 0.80F);

  // Cliff edge at x = 2.15 (adjacent to -0.50 m drop) must have cliff_margin == 1 and trav == 0
  EXPECT_FLOAT_EQ(map.sampleNearestWorld("cliff_margin", 2.16, 0.0), 1.0F);
  EXPECT_FLOAT_EQ(map.sampleNearestWorld("traversability_base", 2.16, 0.0), 0.0F);
}

TEST(TraversabilityAnalyzerTest, PerformanceUnder25MsOn200x200Grid) {
  TerrainMap map(8.0, 8.0, 0.04);  // 200 x 200 cells
  for (int gy = 0; gy < map.sizeY(); ++gy) {
    for (int gx = 0; gx < map.sizeX(); ++gx) {
      double wx = 0.0, wy = 0.0;
      map.gridToWorld(gx, gy, wx, wy);
      map.setAt("elevation", gx, gy, static_cast<float>(0.05 * std::sin(wx) * std::cos(wy)));
    }
  }

  TraversabilityAnalyzer analyzer(RobotTerrainProfile::unitreeG1());
  const auto t0 = std::chrono::steady_clock::now();
  analyzer.analyze(map, 0.0, 0.0, 4.0);
  const auto t1 = std::chrono::steady_clock::now();
  const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
  EXPECT_LT(ms, 25.0) << "TraversabilityAnalyzer took " << ms << " ms";
}

TEST(TraversabilityAnalyzerTest, OverhangLowClearanceLethalForG1PassableForGo2) {
  TerrainMap map(4.0, 4.0, 0.04);
  for (int gy = 0; gy < map.sizeY(); ++gy) {
    for (int gx = 0; gx < map.sizeX(); ++gx) {
      double wx = 0.0, wy = 0.0;
      map.gridToWorld(gx, gy, wx, wy);
      map.setAt("elevation", gx, gy, 0.0F);
      if (wx >= 0.5 && wx <= 1.2) {
        map.setAt("ceiling_elevation", gx, gy, 1.00F);  // Low 1.0 m overhang
      } else if (wx >= -1.2 && wx <= -0.5) {
        map.setAt("ceiling_elevation", gx, gy, 1.80F);  // High 1.8 m bridge
      }
    }
  }

  TraversabilityAnalyzer g1_analyzer(RobotTerrainProfile::unitreeG1());
  g1_analyzer.analyze(map, 0.0, 0.0, 3.0);
  EXPECT_FLOAT_EQ(map.sampleNearestWorld("traversability_base", 0.85, 0.0), 0.0F);
  EXPECT_FLOAT_EQ(map.sampleNearestWorld("foothold_score", 0.85, 0.0), 0.0F);
  EXPECT_GT(map.sampleNearestWorld("traversability_base", -0.85, 0.0), 0.90F);

  TraversabilityAnalyzer go2_analyzer(RobotTerrainProfile::unitreeGo2());
  go2_analyzer.analyze(map, 0.0, 0.0, 3.0);
  EXPECT_GT(map.sampleNearestWorld("traversability_base", 0.85, 0.0), 0.90F);
}

}  // namespace
