#!/usr/bin/env python3
"""Runs the 120-episode (40 runs x 3 baselines) C++ ablation benchmark and generates summary markdown."""

import json
import os
import subprocess
import sys
from pathlib import Path


def resolve_docker_image() -> str:
    env_img = os.environ.get("ROS2_DOCKER_IMAGE")
    if env_img:
        return env_img
    for candidate in ("legged-terrain-nav:humble", "g1nav_nav2:latest"):
        res = subprocess.run(
            ["docker", "image", "inspect", candidate],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            check=False,
        )
        if res.returncode == 0:
            return candidate
    return "legged-terrain-nav:humble"


def main() -> int:
    repo_dir = Path(__file__).resolve().parent.parent
    results_dir = repo_dir / "benchmarks" / "results"
    results_dir.mkdir(parents=True, exist_ok=True)
    json_out = results_dir / "ablation_results.json"
    md_out = results_dir / "ablation_summary.md"

    image = resolve_docker_image()
    runner_rel = "/ws/install/legged_nav_bringup/lib/legged_nav_bringup/terrain_nav_benchmark_runner"

    cmd = [
        "docker",
        "run",
        "--rm",
        "--entrypoint",
        "/bin/bash",
        "-u",
        f"{os.getuid()}:{os.getgid()}",
        "-e",
        "HOME=/tmp",
        "-v",
        f"{repo_dir}:/ws",
        "-w",
        "/ws",
        image,
        "-c",
        f"source /opt/ros/humble/setup.bash && source /ws/install/setup.bash && {runner_rel} /ws/benchmarks/results/ablation_results.json",
    ]

    print("[run_ablation_benchmark] Running C++ ablation harness (120 closed-loop episodes)...")
    proc = subprocess.run(cmd, check=False, text=True)
    if proc.returncode != 0:
        print(f"Benchmark runner failed with exit code {proc.returncode}", file=sys.stderr)
        return proc.returncode

    data = json.loads(json_out.read_text())
    lines = [
        "# Ablation Benchmark Summary (40 Runs x 3 Baselines = 120 Episodes)",
        "",
        "| Configuration | Success Rate | Fall Rate | Mean Max Roll (deg) | Foothold Violation | Velocity Jerk RMS |",
        "| :--- | :---: | :---: | :---: | :---: | :---: |",
    ]
    for b in data["baselines"]:
        lines.append(
            f"| **{b['name']}** | {b['success_rate_pct']:.1f}% | {b['fall_rate_pct']:.1f}% | "
            f"{b['mean_max_roll_deg']:.2f}° | {b['foothold_violation_pct']:.2f}% | {b['velocity_jerk_rms']:.2f} |"
        )

    lines.extend([
        "",
        "## Per-Stage Real Measured Latency (B3 Full System)",
        "",
        "| Module | p50 (ms) | p95 (ms) | p99 (ms) | Target |",
        "| :--- | :---: | :---: | :---: | :---: |",
    ])
    b3 = data["baselines"][-1]
    lat = b3["latency_ms"]
    lines.append(f"| M1+M2 Elevation & Traversability | {lat['m12_p50']:.2f} | {lat['m12_p95']:.2f} | {lat['m12_p99']:.2f} | < 25 ms |")
    lines.append(f"| M3 Terrain Hybrid A* Global | {lat['m3_global_p50']:.2f} | {lat['m3_global_p95']:.2f} | {lat['m3_global_p99']:.2f} | < 80 ms |")
    lines.append(f"| M3 Legged MPPI Local | {lat['m3_mppi_p50']:.2f} | {lat['m3_mppi_p95']:.2f} | {lat['m3_mppi_p99']:.2f} | < 15 ms |")
    lines.append(f"| M4 Footstep Feasibility Filter | {lat['m4_footstep_p50']:.2f} | {lat['m4_footstep_p95']:.2f} | {lat['m4_footstep_p99']:.2f} | < 2 ms |")

    lines.extend(["", "## Per-Terrain Breakdown (10 runs each)", "", "| Baseline | Slopes/Rough | Stairs/Platforms | Negative Obstacles | Dynamic Clutter |", "| :--- | :---: | :---: | :---: | :---: |"])
    for b in data["baselines"]:
        pt = b["per_terrain"]
        def fmt(k):
            return f"{pt[k]['successes']}/10 ok ({pt[k]['falls']} fall)"
        lines.append(
            f"| **{b['name']}** | {fmt('bench_01_slopes_rough')} | {fmt('bench_02_stairs_platforms')} | "
            f"{fmt('bench_03_negative_obstacles')} | {fmt('bench_04_dynamic_clutter')} |"
        )

    md_out.write_text("\n".join(lines) + "\n")
    print(f"Generated {md_out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
