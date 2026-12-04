# Ablation Benchmark Summary (40 Runs x 3 Baselines = 120 Episodes)

| Configuration | Success Rate | Fall Rate | Mean Max Roll (deg) | Foothold Violation | Velocity Jerk RMS |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **B1_Standard_2D_Nav2** | 0.0% | 25.0% | 4.68° | 0.27% | 8.96 |
| **B2_Elevation_NoAniso_NoFootstep** | 95.0% | 0.0% | 2.31° | 3.55% | 2.69 |
| **B3_Full_Terrain_Nav** | 97.5% | 0.0% | 1.92° | 0.88% | 2.27 |

## Per-Stage Real Measured Latency (B3 Full System)

| Module | p50 (ms) | p95 (ms) | p99 (ms) | Target |
| :--- | :---: | :---: | :---: | :---: |
| M1+M2 Elevation & Traversability | 3.88 | 5.25 | 5.91 | < 25 ms |
| M3 Terrain Hybrid A* Global | 0.09 | 3.41 | 6.29 | < 80 ms |
| M3 Legged MPPI Local | 0.48 | 0.64 | 0.68 | < 15 ms |
| M4 Footstep Feasibility Filter | 0.01 | 0.01 | 0.02 | < 2 ms |

## Per-Terrain Breakdown (10 runs each)

| Baseline | Slopes/Rough | Stairs/Platforms | Negative Obstacles | Dynamic Clutter |
| :--- | :---: | :---: | :---: | :---: |
| **B1_Standard_2D_Nav2** | 0/10 ok (0 fall) | 0/10 ok (0 fall) | 0/10 ok (10 fall) | 0/10 ok (0 fall) |
| **B2_Elevation_NoAniso_NoFootstep** | 9/10 ok (0 fall) | 9/10 ok (0 fall) | 10/10 ok (0 fall) | 10/10 ok (0 fall) |
| **B3_Full_Terrain_Nav** | 9/10 ok (0 fall) | 10/10 ok (0 fall) | 10/10 ok (0 fall) | 10/10 ok (0 fall) |
