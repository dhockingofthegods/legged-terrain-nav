# MuJoCo 3.x Closed-Loop RL Physics Benchmark (5 Episodes)

- **Success Rate**: 5/5 (100.0%)
- **Fall Rate**: 0/5 (0.0%)

| Episode | Robot | MuJoCo Scene | Goal | Status | Elapsed | Final Pose (`x, y, z`) | Min `z` | Max Tilt | Recoveries |
| :--- | :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **G1_Flat_Forward** | G1 | `bench_00_flat` | `(2.2, 0.4)` | **SUCCEEDED** | `4.86 s` | `(+2.05, +0.24, 0.775 m)` | `0.761 m` | `4.6°` | `0` |
| **G1_Flat_Diagonal** | G1 | `bench_00_flat` | `(2.0, -0.6)` | **SUCCEEDED** | `4.11 s` | `(+1.84, -0.46, 0.773 m)` | `0.761 m` | `4.6°` | `0` |
| **Go2_Slopes_12deg_Cobbles** | GO2 | `bench_01_slopes_rough` | `(2.2, 0.0)` | **SUCCEEDED** | `8.16 s` | `(+1.94, +0.07, 0.521 m)` | `0.347 m` | `17.5°` | `0` |
| **Go2_Negative_Trench_045m** | GO2 | `bench_03_negative_obstacles` | `(2.8, 0.0)` | **SUCCEEDED** | `16.96 s` | `(+2.70, +0.26, 0.372 m)` | `0.345 m` | `9.2°` | `0` |
| **Go2_Dynamic_Clutter_Slope** | GO2 | `bench_04_dynamic_clutter` | `(2.6, 0.0)` | **SUCCEEDED** | `15.21 s` | `(+2.35, +0.07, 0.517 m)` | `0.347 m` | `13.0°` | `0` |
