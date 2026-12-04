#include <gtest/gtest.h>

#include <chrono>
#include <cmath>

#include "footstep_feasibility/footstep_feasibility_core.hpp"
#include "terrain_elevation_mapping/traversability_analyzer.hpp"

namespace {

using footstep_feasibility::FootstepConfig;
using footstep_feasibility::FootstepFeasibilityCore;
using nav2_terrain_plugins::ControlCmd;
using nav2_terrain_plugins::RobotState2D;
using terrain_elevation_mapping::RobotTerrainProfile;
using terrain_elevation_mapping::TerrainMap;
using terrain_elevation_mapping::TraversabilityAnalyzer;

TEST(FootstepFeasibilityTest, SnapsFootholdOffStairEdgeAndUnder2Ms) {
  TerrainMap map(4.0, 4.0, 0.025);
  for (int gy = 0; gy < map.sizeY(); ++gy) {
    for (int gx = 0; gx < map.sizeX(); ++gx) {
      double wx = 0.0, wy = 0.0;
      map.gridToWorld(gx, gy, wx, wy);
      // 14 cm stair step at x = 0.10 m
      map.setAt("elevation", gx, gy, (wx >= 0.10) ? 0.14F : 0.0F);
    }
  }
  TraversabilityAnalyzer analyzer(RobotTerrainProfile::unitreeG1());
  analyzer.analyze(map, 0.0, 0.0, 1.8);

  FootstepFeasibilityCore filter;
  RobotState2D state{0.0, 0.0, 0.0, 0.5, 0.0, 0.0};
  // Nominal step 1 lands right near x = 0.5 * 0.4 * 0.5 = 0.10 (the eroded stair edge!)
  ControlCmd cmd{0.50, 0.0, 0.0};

  const auto t0 = std::chrono::steady_clock::now();
  const auto res = filter.evaluate(&map, &map, state, cmd, 0);
  const auto t1 = std::chrono::steady_clock::now();
  const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

  ASSERT_EQ(res.steps.size(), 2U);
  EXPECT_TRUE(res.steps[0].is_feasible);
  EXPECT_TRUE(res.steps[0].is_snapped);
  EXPECT_GE(res.steps[0].foothold_score, 0.25F);
  EXPECT_LT(ms, 2.0) << "Footstep filter took " << ms << " ms";
}

TEST(FootstepFeasibilityTest, ClampsVelocityBeforeUncrossableCliff) {
  TerrainMap map(4.0, 4.0, 0.025);
  for (int gy = 0; gy < map.sizeY(); ++gy) {
    for (int gx = 0; gx < map.sizeX(); ++gx) {
      double wx = 0.0, wy = 0.0;
      map.gridToWorld(gx, gy, wx, wy);
      // Cliff starts right in front at x = 0.05 m
      map.setAt("elevation", gx, gy, (wx > 0.05) ? -0.60F : 0.0F);
    }
  }
  TraversabilityAnalyzer analyzer(RobotTerrainProfile::unitreeG1());
  analyzer.analyze(map, -0.2, 0.0, 1.8);

  FootstepFeasibilityCore filter;
  RobotState2D state{-0.1, 0.0, 0.0, 0.6, 0.0, 0.0};
  ControlCmd cmd{0.65, 0.0, 0.0};

  const auto res = filter.evaluate(&map, &map, state, cmd, 0);
  // Safe filter must dramatically reduce forward velocity or stop before the cliff
  EXPECT_LT(res.cmd_safe.vx, cmd.vx);
}

TEST(FootstepFeasibilityTest, EnforcesMinimumInterFootClearance) {
  TerrainMap map(4.0, 4.0, 0.025);
  for (int gy = 0; gy < map.sizeY(); ++gy) {
    for (int gx = 0; gx < map.sizeX(); ++gx) {
      map.setAt("elevation", gx, gy, 0.0F);
    }
  }
  TraversabilityAnalyzer analyzer(RobotTerrainProfile::unitreeG1());
  analyzer.analyze(map, 0.0, 0.0, 1.8);

  FootstepConfig cfg;
  cfg.min_interfoot_dist_m = 0.16;
  FootstepFeasibilityCore filter(cfg);
  RobotState2D state{0.0, 0.0, 0.0, 0.0, -0.4, 0.0};
  ControlCmd cmd{0.0, -0.40, 0.0};  // Strong right sidestep with left foot swinging

  const auto res = filter.evaluate(&map, &map, state, cmd, 0);
  ASSERT_EQ(res.steps.size(), 2U);
  const double stance_y = -cfg.hip_half_width_m;
  const double dist = std::hypot(res.steps[0].x - 0.0, res.steps[0].y - stance_y);
  if (res.steps[0].is_feasible) {
    EXPECT_GE(dist, cfg.min_interfoot_dist_m - 1.0e-5);
  }
}

TEST(FootstepFeasibilityTest, CbfQpSmoothlyModulatesVelocityAndUnder1Ms) {
  TerrainMap map(4.0, 4.0, 0.04);
  for (int gy = 0; gy < map.sizeY(); ++gy) {
    for (int gx = 0; gx < map.sizeX(); ++gx) {
      double wx = 0.0, wy = 0.0;
      map.gridToWorld(gx, gy, wx, wy);
      map.setAt("elevation", gx, gy, (wx > 0.16) ? -0.55F : 0.0F);
    }
  }
  TraversabilityAnalyzer analyzer(RobotTerrainProfile::unitreeG1());
  analyzer.analyze(map, -0.2, 0.0, 1.8);

  FootstepConfig cfg;
  cfg.enable_cbf_qp = true;
  FootstepFeasibilityCore filter(cfg);
  RobotState2D state{-0.12, 0.0, 0.0, 0.55, 0.0, 0.0};
  ControlCmd prev_safe{0.55, 0.0, 0.0};
  ControlCmd cmd_raw{0.68, 0.0, 0.0};

  const auto t0 = std::chrono::steady_clock::now();
  const auto res = filter.evaluate(
      &map, &map, state, cmd_raw, 0, footstep_feasibility::StanceFootObservation{}, &prev_safe);
  const auto t1 = std::chrono::steady_clock::now();
  const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

  EXPECT_TRUE(res.cbf_active);
  EXPECT_LT(res.cmd_safe.vx, cmd_raw.vx);
  EXPECT_LE(std::abs(res.cmd_safe.vx - prev_safe.vx), cfg.max_accel_x * cfg.filter_dt_sec + 1.0e-5);
  EXPECT_LT(ms, 1.0) << "CBF-QP took " << ms << " ms";
}

TEST(FootstepFeasibilityTest, QuadrupedDiagonalTrotProjectsAndChecksBothFeet) {
  TerrainMap map(4.0, 4.0, 0.04);
  for (int gy = 0; gy < map.sizeY(); ++gy) {
    for (int gx = 0; gx < map.sizeX(); ++gx) {
      map.setAt("elevation", gx, gy, 0.0F);
    }
  }
  TraversabilityAnalyzer analyzer(RobotTerrainProfile::unitreeGo2());
  analyzer.analyze(map, 0.0, 0.0, 1.8);

  FootstepConfig cfg;
  cfg.gait_mode = footstep_feasibility::RobotGaitMode::kQuadruped4Foot;
  cfg.step_period_sec = 0.28;
  cfg.hip_half_width_m = 0.14;
  cfg.hip_half_length_m = 0.193;
  FootstepFeasibilityCore filter(cfg);

  RobotState2D state{0.0, 0.0, 0.0, 0.45, 0.0, 0.0};
  ControlCmd cmd{0.45, 0.0, 0.0};
  footstep_feasibility::StanceFootObservation stance{true, 0.0, -0.14, 0.0, 1};

  const auto res = filter.evaluate(&map, &map, state, cmd, 0, stance, nullptr);
  ASSERT_EQ(res.steps.size(), 4U);  // FL+RR active swing pair + FR+RL lookahead pair
  EXPECT_EQ(res.steps[0].foot_id, 0);
  EXPECT_EQ(res.steps[1].foot_id, 3);
  EXPECT_TRUE(res.steps[0].is_feasible);
  EXPECT_TRUE(res.steps[1].is_feasible);
  EXPECT_GT(res.steps[0].x, res.steps[1].x);
}

}  // namespace
