# MuJoCo Simulation & Benchmark Worlds

## 1. Generate the Benchmark MJCF Scenes

Ensure external robot assets are available (`UNITREE_MUJOCO_DIR` defaulting to `~/unitree_mujoco` and `MUJOCO_MENAGERIE_DIR` defaulting to `~/mujoco_menagerie`), then run:

```bash
python3 sim_mujoco/terrain_generator.py --robot all
```

Generates per-robot scenes under `sim_mujoco/models/{g1,go2}/`:
- `bench_00_flat.xml`
- `bench_01_slopes_rough.xml`
- `bench_02_stairs_platforms.xml`
- `bench_03_negative_obstacles.xml`
- `bench_04_dynamic_clutter.xml`

## 2. Headless 500 Hz Sensor & Physics Smoke Test

```bash
python3 sim_mujoco/mujoco_ros2_bridge/mujoco_g1_bridge.py \
  --scene bench_02_stairs_platforms --headless-smoke-test --steps 250
```
