# Architecture & Empirical Validation Report (`legged-terrain-nav`)

## 1. Environment & Hardware Audit

- **Host**: Ubuntu 22.04.5 LTS, 16 CPU threads, 14 GiB RAM, NVIDIA GeForce RTX 4060 Laptop GPU (8188 MiB VRAM).
- **ROS 2 / Nav2 Toolchain**: Verified ROS 2 Humble (`legged-terrain-nav:humble` / `g1nav_nav2:latest`) Docker environment containing `nav2_core`, `nav2_costmap_2d`, `nav2_util`, `nav2_behavior_tree`, `behaviortree_cpp_v3`, `pluginlib`, `rosidl_default_generators`, `Eigen3`, `OpenMP`, `matplotlib`, and `ament_cmake_gtest`.
- **MuJoCo Simulation**: Verified Python MuJoCo (`~/.venv` with `mujoco`, `torch`, `numpy`, `scipy`, `cv2`), Unitree G1 (`sim_mujoco/models/robots/g1_12dof.xml` + `$UNITREE_MUJOCO_DIR/unitree_robots/g1/meshes`), and Unitree Go2 (`$MUJOCO_MENAGERIE_DIR/unitree_go2/go2.xml`).
- **Pretrained Locomotion Policies**: Local TorchScript weights verified on disk at `sim_mujoco/policies/g1/motion.pt` (47-dim observation) and `sim_mujoco/policies/go2/go2_policy.pt` (48-dim observation), automatically loaded by `sim_mujoco/mujoco_ros2_bridge/locomotion_policy.py`.
- **Project 2 Integration Target**: Verified sibling workspace `../legged-lio-slam` (`LeggedLioNode` publishing `nav_msgs/msg/Odometry` on `/legged_lio/odometry`).

---

## 2. Engineering Architecture & Upgrades Implemented

1. **Zero-Dependency Eigen `TerrainMap` + Optional `grid_map` Adapter**:
   - Implemented an Eigen-backed circular-buffer `TerrainMap` (`O(W+H)` robot-centric shift without resampling) + `terrain_nav_msgs/msg/TerrainGrid` always compiled, alongside conditional `grid_map_ros`/`grid_map_msgs` adapter support (`#ifdef HAVE_GRID_MAP`) for `docker/Dockerfile` builds.
2. **2.5D+ Overhead Clearance (`"ceiling_elevation"`) & Timestamped TF**:
   - `ElevationMapper` separates points at least `overhang_min_gap_m` (`0.75 m`) above observed floor height into a dedicated `"ceiling_elevation"` layer (shifted cleanly during stance-foot Z drift compensation), allowing `TraversabilityAnalyzer` to enforce robot-specific head clearance (`1.35 m` G1 vs `0.55 m` Go2).
   - `elevation_mapper_node` performs timestamped `tf2_ros::Buffer::lookupTransform` matching point-cloud headers, falling back safely to `tf2::TimePointZero`.
3. **Stair-Safe Ghost-Wall Clearing & DDA Raycasting Visibility Cleanup**:
   - Fixed unconditional `clear_cnt` wiping in `ElevationMapper::fusePointsOnGrid` and added confirmed lower-surface clearing gated by `innov < -0.25` (strictly exceeding climbable `0.13–0.22 m` stair risers), preventing moving obstacles from leaving phantom walls while preserving crisp stair treads/risers.
4. **Slope-Aligning Hybrid A\* + Predictive Dynamic-Obstacle MPPI w/ Bumpless Anti-Windup**:
   - `TerrainHybridAStarCore` evaluates current-pose cross-slope roll so a robot spawned/disturbed sideways on a slope can perform in-place yaw alignment and strictly roll-reducing maneuvers out of danger.
   - `LeggedMPPICore` accepts `DynamicObstacle2D` predictions checked across torso center, nose (`+0.34 m`), and tail (`-0.22 m`) along the horizon, paired with `syncExecutedCommand(...)` fed from `/cmd_vel_safe` and a perception-driven moving-cluster velocity tracker in `LeggedMPPIController`.
5. **Contact-Synced Bipedal / Quadrupedal Eigen3 Dykstra CBF-QP Safety Filter**:
   - `FootstepFeasibilityCore` supports `kBiped2Foot` (synced with `/foot_contacts/stance_point`) and `kQuadruped4Foot` (diagonal FL+RR / FR+RL trot pairs) plus a dependency-free Eigen3 Dykstra alternating-projection CBF-QP filter enforcing cliff/lethal half-space barriers, acceleration bounds, and coupled velocity ellipsoids in `< 0.02 ms`.

---

## 3. Verified Unit Tests (26 CTests / 21 GTest Cases — All Passing)

Built in `Release` (`-O3`) with zero compiler warnings inside `g1nav_nav2:latest` via `./scripts/build_and_test_docker.sh`:
- `test_elevation_mapper` (**6/6 PASS**, `4 ms`): Circular-buffer shift preservation, 1D Kalman fusion & outlier vs 3-hit new-obstacle promotion, stance-foot Z-drift compensation, DDA raycasting visibility cleanup, `"ceiling_elevation"` overhang preservation, pose-covariance variance inflation.
- `test_traversability_analyzer` (**4/4 PASS**, `11 ms`): PCA slope accuracy on synthetic 15° ramp, stair-edge erosion + negative-obstacle cliff detection, `200x200` runtime `< 25 ms`, profile-aware overhang clearance (`lethal` for G1 `1.35 m`, `passable` for Go2 `0.55 m`).
- `test_hybrid_astar` (**3/3 PASS**, `28 ms`): Negative-obstacle pit detouring, contour-perpendicular stair climbing, cross-slope heading alignment recovery.
- `test_legged_mppi` (**3/3 PASS**, `42 ms`): Coupled ellipsoid + acceleration bounds & latency, variance/cliff speed modulation, predicted dynamic-obstacle avoidance & `/cmd_vel_safe` bumpless anti-windup.
- `test_footstep_feasibility` (**5/5 PASS**, `8 ms`): Stair-edge foothold snapping (`< 2 ms`), cliff velocity clamping, minimum inter-foot clearance, Eigen3 CBF-QP smooth modulation (`< 1 ms`), quadruped diagonal trot dual-foot projection & check.
- Plus `5` `ament` package/linter checks across the workspace packages = **26 CTests, 0 errors, 0 failures, 0 skipped** (`0.60 s` real CTest time).

Also verified `pluginlib` exports in `install/nav2_terrain_plugins`:
- `costmap_plugins.xml` & `nav2_core_plugins.xml` installed.
- `BT_RegisterNodesFromPlugin` exported in `libnav2_legged_bt_nodes.so`.
- `class_loader` registrations exported for `TerrainTraversabilityLayer`, `TerrainHybridAStarPlanner`, and `LeggedMPPIController` in `libnav2_terrain_plugins.so`.

---

## 4. Closed-Loop C++ Ablation Benchmark (120 Episodes: 10 Runs x 4 Terrains x 3 Baselines)

Generated by `python3 benchmarks/run_ablation_benchmark.py` (`terrain_nav_benchmark_runner`, results stored in `benchmarks/results/ablation_results.json` and `benchmarks/results/ablation_summary.md`):

| Configuration | Success Rate | Fall Rate | Mean Max Roll (deg) | Foothold Violation | Velocity Jerk RMS |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **B1_Standard_2D_Nav2** | 0.0% | 25.0% | 4.68° | 0.27% | 8.96 |
| **B2_Elevation_NoAniso_NoFootstep** | 95.0% | 0.0% | 2.31° | 3.55% | 2.69 |
| **B3_Full_Terrain_Nav** | **97.5%** | **0.0%** | **1.92°** | **0.88%** | **2.27** |

### Per-Stage Real Measured Latency (`B3_Full_Terrain_Nav`)

| Module | p50 (ms) | p95 (ms) | p99 (ms) | Budget | Status |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **M1+M2** 2.5D+ Elevation & Traversability | 3.88 | **5.25** | 5.91 | < 25 ms p95 | PASS |
| **M3** Terrain Hybrid A* Global Planner | 0.09 | **3.41** | 6.29 | < 80 ms p95 | PASS |
| **M3** Legged MPPI Local Controller | 0.48 | **0.64** | 0.68 | < 15 ms p95 | PASS |
| **M4** Footstep Feasibility & CBF-QP Filter | 0.01 | **0.01** | 0.02 | < 2 ms p95 | PASS |

---

## 5. Closed-Loop MuJoCo 3.x + TorchScript RL Benchmark (5 / 5 Passing)

Generated by `python3 benchmarks/run_mujoco_physics_benchmark.py` (500 Hz full-body rigid-body physics + `mj_multiRay` LiDAR + depth renderer bridged via TCP/UDP into Docker ROS 2 Humble Nav2; results stored in `benchmarks/results/mujoco_physics_results.json` and `benchmarks/results/mujoco_physics_summary.md`):

| Episode | Robot | MuJoCo Scene | Goal | Status | Elapsed | Final Pose (`x, y, z`) | Min `z` | Max Tilt | Recoveries |
| :--- | :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **G1_Flat_Forward** | G1 | `bench_00_flat` | `(2.2, 0.4)` | **SUCCEEDED** | `4.86 s` | `(+2.05, +0.24, 0.775 m)` | `0.761 m` | `4.6°` | `0` |
| **G1_Flat_Diagonal** | G1 | `bench_00_flat` | `(2.0, -0.6)` | **SUCCEEDED** | `4.11 s` | `(+1.84, -0.46, 0.773 m)` | `0.761 m` | `4.6°` | `0` |
| **Go2_Slopes_12deg_Cobbles** | GO2 | `bench_01_slopes_rough` | `(2.2, 0.0)` | **SUCCEEDED** | `8.16 s` | `(+1.94, +0.07, 0.521 m)` | `0.347 m` | `17.5°` | `0` |
| **Go2_Negative_Trench_045m** | GO2 | `bench_03_negative_obstacles` | `(2.8, 0.0)` | **SUCCEEDED** | `16.96 s` | `(+2.70, +0.26, 0.372 m)` | `0.345 m` | `9.2°` | `0` |
| **Go2_Dynamic_Clutter_Slope** | GO2 | `bench_04_dynamic_clutter` | `(2.6, 0.0)` | **SUCCEEDED** | `15.21 s` | `(+2.35, +0.07, 0.517 m)` | `0.347 m` | `13.0°` | `0` |
