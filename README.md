# legged-terrain-nav

[![CI](https://github.com/dhockingofthegods/legged-terrain-nav/actions/workflows/ci.yml/badge.svg)](https://github.com/dhockingofthegods/legged-terrain-nav/actions/workflows/ci.yml)
[![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/humble/)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)](https://isocpp.org/)
[![Nav2](https://img.shields.io/badge/Nav2-Custom_Plugins-blue)](https://navigation.ros.org/)
[![MuJoCo](https://img.shields.io/badge/Sim-MuJoCo_3.x-orange)](https://mujoco.org/)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

Terrain-Aware Navigation, 2.5D+ Elevation Mapping & CBF-QP Footstep-Feasible Trajectory Generation for Humanoid and Quadruped Robots (**C++17, ROS 2 Humble, Custom Nav2 Plugins, Eigen3, MuJoCo 3.x + TorchScript RL**).

Designed to connect end-to-end with **Project 2** ([legged-lio-slam](https://github.com/dhockingofthegods/legged-lio-slam)) for full-stack legged autonomy.

![Ablation Benchmark](docs/media/ablation_benchmark.png)

---

## System Architecture

```text
  MuJoCo 3.x Simulator (Unitree G1 47-dim RL / Go2 48-dim RL, 500 Hz Physics + mj_multiRay LiDAR + Depth Renderer)
         |  (/lidar/points, /rgbd/points, /odometry/high_rate, /foot_contacts/stance_point)
         v
  [Optional Project 2: legged-lio-slam] ---> /legged_lio/odometry + /legged_lio/deskewed_cloud
         |
         v
  [M1] 2.5D+ Elevation Mapper (C++ TerrainMap, 5 cm base + 2.5 cm near-field, timestamped TF w/ fallback)
       - RGB-D + 3D LiDAR 1D Kalman fusion w/ pose uncertainty propagation
       - Overhead `"ceiling_elevation"` layer (overhang/head-clearance check without corrupting floor Z)
       - Stance-foot Z-drift compensation, stair-safe lower-surface ghost clearing & DDA visibility cleanup
         |
         v
  [M2] Multi-Criteria Traversability & Foothold Scorer (OpenMP C++)
       - Subplane PCA normal, slope, roughness, O(N) step height, negative-obstacle cliff margin
       - Profile-aware overhang clearance (`min_head_clearance_m`: 1.35 m G1 / 0.55 m Go2)
       - Dual outputs: traversability_base (5 cm) & foothold_score (2.5 cm w/ edge erosion)
         |
         v
  [M3] Custom ROS 2 Nav2 C++ Stack (pluginlib + BT.CPP v3)
       - TerrainTraversabilityLayer (nav2_costmap_2d::Layer)
       - TerrainHybridAStarPlanner (nav2_core::GlobalPlanner, anisotropic roll vs pitch + cross-slope alignment recovery)
       - LeggedMPPIController (nav2_core::Controller, asymmetric ellipsoid, predictive moving-cluster avoidance, /cmd_vel_safe anti-windup)
       - Custom BT Nodes: SlowStepBackOnFlat, SmallYawSway, SafeStopStance
         |  (/cmd_vel_raw)
         v
  [M4] Contact-Synced Footstep Feasibility & Eigen3 CBF-QP Safety Filter (footstep_feasibility_node)
       - Bipedal (G1 2-foot w/ /foot_contacts/stance_point sync) & Quadrupedal (Go2 4-foot diagonal trot) projection
       - Convex Eigen3 Dykstra CBF-QP velocity filter -> /cmd_vel_safe + /navigation/footstep_plan + /navigation/terrain_hints
```

---

## Repository Layout

- `src/terrain_nav_msgs/` — ROS 2 message definitions (`TerrainGrid`, `Footstep`, `FootstepPlan`, `TerrainHints`).
- `src/terrain_elevation_mapping/` — **M1 + M2** C++ library (2.5D+ `"ceiling_elevation"`, timestamped TF lookup, stair-safe ghost clearing & raycasting visibility cleanup), ROS 2 node, optional `grid_map_ros` converter, and GTests.
- `src/nav2_terrain_plugins/` — **M3** custom Nav2 `pluginlib` plugins (`TerrainTraversabilityLayer`, `TerrainHybridAStarPlanner` w/ slope-alignment recovery, `LeggedMPPIController` w/ perception-driven `DynamicObstacle2D` tracking & `/cmd_vel_safe` bumpless anti-windup), custom BT nodes (`nav2_legged_bt_nodes`), and GTests.
- `src/footstep_feasibility/` — **M4** bipedal/quadrupedal Raibert capture-point projection, local foothold snapping, Eigen3 Dykstra convex CBF-QP velocity safety filter, and GTests.
- `src/legged_nav_bringup/` — Robot profiles (`robot_profile_g1.yaml`, `robot_profile_go2.yaml`), Nav2 parameters, custom BT XML, launch file, RViz2 config, and 120-episode C++ ablation benchmark runner.
- `sim_mujoco/` — MuJoCo 3.x multi-robot benchmark generator (G1 & Go2 MJCF worlds w/ curved cobble mounds, stairs, negative trench, dynamic clutter), `mj_multiRay` 3D LiDAR, offscreen depth camera, local TorchScript RL policies (`policies/g1/motion.pt`, `policies/go2/go2_policy.pt`), interactive 3D GUI, and ROS 2 TCP/UDP bridge.
- `benchmarks/` — Automated C++ ablation runner (`run_ablation_benchmark.py`), automated 5-episode MuJoCo 3.x RL physics benchmark (`run_mujoco_physics_benchmark.py`), figure plotter (`plot_benchmark_results.py`), and verified JSON/Markdown results.
- `docs/architecture_and_validation.md` — Detailed engineering audit and empirical validation report.

---

## Quickstart

### 1. Build the ROS 2 Humble + Nav2 Docker Image
```bash
docker compose -f docker/docker-compose.yml build
```

*(Optional) Run host environment audit:*
```bash
./scripts/check_env.sh
```

### 2. Build & Run All 26 CTests (21 C++ GTest Cases Across 5 Suites)
```bash
./scripts/build_and_test_docker.sh
```

### 3. Host MuJoCo Simulation Setup & Interactive 3D Verification (Unitree G1 + Go2)

Install Python dependencies for the host simulator (`verified with Python 3.11, MuJoCo 3.x, PyTorch TorchScript`) and clone external robot mesh assets (`unitree_mujoco` for G1 STL meshes, `mujoco_menagerie` for Go2):

```bash
pip install -r sim_mujoco/requirements.txt

# Clone robot asset repositories (if not already present under $HOME)
git clone --depth 1 https://github.com/unitreerobotics/unitree_mujoco.git ~/unitree_mujoco
git clone --depth 1 https://github.com/google-deepmind/mujoco_menagerie.git ~/mujoco_menagerie

# Optional if cloned elsewhere:
# export UNITREE_MUJOCO_DIR=/path/to/unitree_mujoco
# export MUJOCO_MENAGERIE_DIR=/path/to/mujoco_menagerie

# Generate benchmark MJCF scenes for both G1 and Go2:
python3 sim_mujoco/terrain_generator.py --robot all
```

Run interactive 3D GUI or headless physics verification (set `PYTHON_BIN=/path/to/venv/bin/python` if using a virtual environment):
```bash
# Watch Unitree G1 Humanoid stand, walk, and turn with local TorchScript RL policy in 3D:
./scripts/run_mujoco_gui.sh g1 bench_00_flat

# Watch Unitree Go2 Quadruped trot and turn with local TorchScript RL policy in 3D:
./scripts/run_mujoco_gui.sh go2 bench_00_flat

# Try rough slopes, stairs, trenches, or dynamic obstacles (keyboard w/a/s/d/q/e or --cmd):
./scripts/run_mujoco_gui.sh go2 bench_01_slopes_rough --cmd "0.5 0.0 0.0"

# Headless 5-second walking physics verification:
python3 sim_mujoco/mujoco_ros2_bridge/mujoco_g1_bridge.py \
  --robot g1 --scene bench_00_flat --headless-walk-test --cmd "0.5 0.0 0.0" --steps 2500
python3 sim_mujoco/mujoco_ros2_bridge/mujoco_g1_bridge.py \
  --robot go2 --scene bench_00_flat --headless-walk-test --cmd "0.5 0.0 0.0" --steps 2500
```

### 4. Closed-Loop Live Autonomy & Automated 5-Episode MuJoCo RL Benchmark

Host MuJoCo (PyTorch TorchScript RL policy + MuJoCo 3D + `mj_multiRay` LiDAR/RGB-D) bridges in real time over a localhost TCP/UDP relay (`127.0.0.1:9870/9871`) into the Docker ROS 2 Humble Nav2 stack (`legged-terrain-nav:humble` / `g1nav_nav2:latest`):

```bash
# Run the automated 5-episode headless MuJoCo 3.x + TorchScript RL benchmark:
python3 benchmarks/run_mujoco_physics_benchmark.py

# Or launch an interactive closed-loop demo with MuJoCo 3D GUI + RViz2:
./scripts/run_closed_loop_demo.sh go2 bench_03_negative_obstacles --rviz
./scripts/run_closed_loop_demo.sh go2 bench_04_dynamic_clutter --rviz

# Send a navigation goal in a 2nd terminal:
./scripts/send_nav_goal.sh 2.8 0.0 0.0   # for bench_03_negative_obstacles
./scripts/send_nav_goal.sh 2.6 0.0 0.0   # for bench_04_dynamic_clutter
```

### 5. Run 120-Episode Ablation Benchmark (`B1 vs B2 vs B3`) & Regenerate Figures
```bash
python3 benchmarks/run_ablation_benchmark.py
python3 benchmarks/plot_benchmark_results.py
```

### 6. Launch Full Navigation Stack (with Project 2 or Simulator Odometry)
```bash
# Using simulator odometry:
ros2 launch legged_nav_bringup legged_terrain_nav.launch.py robot:=g1 odom_source:=sim

# Coupled with Project 2 (legged-lio-slam):
ros2 launch legged_nav_bringup legged_terrain_nav.launch.py robot:=g1 odom_source:=legged_lio
```

---

## Verified Benchmark Results

### MuJoCo 3.x Closed-Loop RL Physics Benchmark (5 / 5 Succeeded, 0.0% Fall Rate)

![MuJoCo Closed-Loop RL Summary](docs/media/mujoco_closed_loop_summary.png)

| Episode | Robot | MuJoCo Scene | Goal | Status | Elapsed | Final Pose (`x, y, z`) | Min `z` | Max Tilt | Recoveries |
| :--- | :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **G1_Flat_Forward** | G1 | `bench_00_flat` | `(2.2, 0.4)` | **SUCCEEDED** | `4.86 s` | `(+2.05, +0.24, 0.775 m)` | `0.761 m` | `4.6°` | `0` |
| **G1_Flat_Diagonal** | G1 | `bench_00_flat` | `(2.0, -0.6)` | **SUCCEEDED** | `4.11 s` | `(+1.84, -0.46, 0.773 m)` | `0.761 m` | `4.6°` | `0` |
| **Go2_Slopes_12deg_Cobbles** | GO2 | `bench_01_slopes_rough` | `(2.2, 0.0)` | **SUCCEEDED** | `8.16 s` | `(+1.94, +0.07, 0.521 m)` | `0.347 m` | `17.5°` | `0` |
| **Go2_Negative_Trench_045m** | GO2 | `bench_03_negative_obstacles` | `(2.8, 0.0)` | **SUCCEEDED** | `16.96 s` | `(+2.70, +0.26, 0.372 m)` | `0.345 m` | `9.2°` | `0` |
| **Go2_Dynamic_Clutter_Slope** | GO2 | `bench_04_dynamic_clutter` | `(2.6, 0.0)` | **SUCCEEDED** | `15.21 s` | `(+2.35, +0.07, 0.517 m)` | `0.347 m` | `13.0°` | `0` |

### 120-Episode C++ Ablation Study (`40 Runs x 3 Baselines`)

| Configuration | Success Rate | Fall Rate | Mean Max Roll (deg) | Foothold Violation | Velocity Jerk RMS |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **B1_Standard_2D_Nav2** | 0.0% | 25.0% | 4.68° | 0.27% | 8.96 |
| **B2_Elevation_NoAniso_NoFootstep** | 95.0% | 0.0% | 2.31° | 3.55% | 2.69 |
| **B3_Full_Terrain_Nav** | **97.5%** | **0.0%** | **1.92°** | **0.88%** | **2.27** |

Per-terrain breakdown (`10` randomized seeds per terrain):
- **B1**: Slopes/Rough `0/10`, Stairs/Platforms `0/10`, Negative Obstacles `0/10` (`10` falls), Dynamic Clutter `0/10`
- **B2**: Slopes/Rough `9/10`, Stairs/Platforms `9/10`, Negative Obstacles `10/10`, Dynamic Clutter `10/10`
- **B3**: Slopes/Rough `9/10`, Stairs/Platforms **`10/10`**, Negative Obstacles **`10/10`**, Dynamic Clutter **`10/10`** (`0` falls across all `40` runs)

Per-stage real measured latencies (`B3_Full_Terrain_Nav`, Release `-O3`):
- **M1+M2 Elevation & Traversability**: `3.88 ms` p50 / **`5.25 ms` p95** / `5.91 ms` p99 (`< 25 ms` target)
- **M3 Terrain Hybrid A\* Global**: `0.09 ms` p50 / **`3.41 ms` p95** / `6.29 ms` p99 (`< 80 ms` target)
- **M3 Legged MPPI Local**: `0.48 ms` p50 / **`0.64 ms` p95** / `0.68 ms` p99 (`< 15 ms` target)
- **M4 Footstep Feasibility Filter (incl. Eigen3 CBF-QP)**: `0.01 ms` p50 / **`0.01 ms` p95** / `0.02 ms` p99 (`< 2 ms` target)

---

## Citation & License

If you use this project in your research, please cite it using [CITATION.cff](CITATION.cff).

- **Author & Maintainer**: Nguyen Dac Hoc ([`dhockingofthegods`](https://github.com/dhockingofthegods)) — `nguyendachoc1102@gmail.com`
- **License**: Released under the [MIT License](LICENSE).
