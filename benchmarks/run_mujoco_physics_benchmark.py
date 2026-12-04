#!/usr/bin/env python3
"""Automated multi-episode headless MuJoCo 3.x (500 Hz + TorchScript RL) closed-loop Nav2 benchmark."""

from __future__ import annotations

import json
import os
import re
import signal
import socket
import subprocess
import sys
import time
from dataclasses import asdict, dataclass
from pathlib import Path


@dataclass
class EpisodeSpec:
    name: str
    robot: str
    scene: str
    goal_x: float
    goal_y: float
    goal_yaw: float
    timeout_sec: float


def resolve_python() -> str:
    env_py = os.environ.get("PYTHON_BIN")
    if env_py and Path(env_py).exists():
        return env_py
    venv_py = Path.home() / ".venv" / "bin" / "python"
    if venv_py.exists():
        return str(venv_py)
    return sys.executable


def resolve_docker_image() -> str:
    env_img = os.environ.get("ROS2_DOCKER_IMAGE")
    if env_img:
        return env_img
    for cand in ("legged-terrain-nav:humble", "g1nav_nav2:latest"):
        res = subprocess.run(
            ["docker", "image", "inspect", cand],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            check=False,
        )
        if res.returncode == 0:
            return cand
    return "legged-terrain-nav:humble"


def wait_for_tcp_port(host: str, port: int, timeout_s: float = 12.0) -> bool:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        try:
            with socket.create_connection((host, port), timeout=0.3):
                return True
        except OSError:
            time.sleep(0.25)
    return False


def run_episode(repo_dir: Path, image: str, py_bin: str, spec: EpisodeSpec) -> dict:
    container = "legged_nav_bench"
    subprocess.run(["docker", "rm", "-f", container], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)

    docker_cmd = [
        "docker", "run", "-d", "--rm",
        "--entrypoint", "/bin/bash",
        "--network", "host",
        "--name", container,
        "-v", f"{repo_dir}:/ws",
        image,
        "-c",
        (
            "set -e\n"
            "source /opt/ros/humble/setup.bash\n"
            "source /ws/install/setup.bash\n"
            f"python3 /ws/sim_mujoco/mujoco_ros2_bridge/sim_tcp_ros2_relay.py --robot {spec.robot} &\n"
            f"exec ros2 launch legged_nav_bringup legged_terrain_nav.launch.py "
            f"robot:={spec.robot} odom_source:=sim rviz:=false\n"
        ),
    ]

    sim_proc: subprocess.Popen | None = None
    sim_stdout = ""
    goal_stdout = ""
    succeeded = False
    elapsed_sec = spec.timeout_sec
    recoveries = 0

    try:
        subprocess.run(docker_cmd, check=True, stdout=subprocess.DEVNULL)
        if not wait_for_tcp_port("127.0.0.1", 9870, timeout_s=15.0):
            raise RuntimeError("Timed out waiting for sim_tcp_ros2_relay port 9870")

        sim_cmd = [
            py_bin,
            str(repo_dir / "sim_mujoco" / "mujoco_ros2_bridge" / "mujoco_g1_bridge.py"),
            "--robot", spec.robot,
            "--scene", spec.scene,
            "--relay",
            "--duration", str(spec.timeout_sec + 12.0),
        ]
        sim_proc = subprocess.Popen(
            sim_cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )

        # Allow MuJoCo RL controller & elevation map to initialize and populate initial scan
        time.sleep(3.5)

        goal_cmd = [
            str(repo_dir / "scripts" / "send_nav_goal.sh"),
            str(spec.goal_x),
            str(spec.goal_y),
            str(spec.goal_yaw),
            str(spec.timeout_sec),
            container,
        ]
        goal_res = subprocess.run(goal_cmd, capture_output=True, text=True, check=False)
        goal_stdout = goal_res.stdout + "\n" + goal_res.stderr
        succeeded = (goal_res.returncode == 0)

        m_time = re.search(r"in\s+([0-9]+\.[0-9]+)s", goal_stdout)
        if m_time:
            elapsed_sec = float(m_time.group(1))
        rec_matches = re.findall(r"recoveries=(\d+)", goal_stdout)
        if rec_matches:
            recoveries = int(rec_matches[-1])

        if sim_proc.poll() is None:
            sim_proc.send_signal(signal.SIGTERM)
            try:
                sim_stdout, _ = sim_proc.communicate(timeout=5.0)
            except subprocess.TimeoutExpired:
                sim_proc.kill()
                sim_stdout, _ = sim_proc.communicate()
        else:
            sim_stdout, _ = sim_proc.communicate()

    finally:
        if sim_proc is not None and sim_proc.poll() is None:
            sim_proc.kill()
            sim_proc.communicate()
        subprocess.run(["docker", "rm", "-f", container], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)

    final_x, final_y, final_z = 0.0, 0.0, 0.0
    min_z = 0.0
    max_tilt_deg = 0.0
    m_sum = re.search(
        r"final_pos=\(([+-]?[0-9.]+),([+-]?[0-9.]+),([+-]?[0-9.]+)\)\s+min_z=([0-9.]+)m\s+max_tilt=([0-9.]+)deg",
        sim_stdout,
    )
    if m_sum:
        final_x = float(m_sum.group(1))
        final_y = float(m_sum.group(2))
        final_z = float(m_sum.group(3))
        min_z = float(m_sum.group(4))
        max_tilt_deg = float(m_sum.group(5))

    fell = (min_z < (0.45 if spec.robot == "g1" else 0.18)) or (max_tilt_deg > 45.0)

    return {
        "name": spec.name,
        "robot": spec.robot,
        "scene": spec.scene,
        "goal": [spec.goal_x, spec.goal_y, spec.goal_yaw],
        "succeeded": succeeded,
        "fell": fell,
        "elapsed_sec": round(elapsed_sec, 2),
        "final_pos": [round(final_x, 3), round(final_y, 3), round(final_z, 3)],
        "min_z_m": round(min_z, 3),
        "max_tilt_deg": round(max_tilt_deg, 1),
        "recoveries": recoveries,
    }


def main() -> int:
    repo_dir = Path(__file__).resolve().parent.parent
    results_dir = repo_dir / "benchmarks" / "results"
    results_dir.mkdir(parents=True, exist_ok=True)
    json_out = results_dir / "mujoco_physics_results.json"
    md_out = results_dir / "mujoco_physics_summary.md"

    py_bin = resolve_python()
    image = resolve_docker_image()

    episodes = [
        EpisodeSpec("G1_Flat_Forward", "g1", "bench_00_flat", 2.2, 0.4, 0.0, 30.0),
        EpisodeSpec("G1_Flat_Diagonal", "g1", "bench_00_flat", 2.0, -0.6, -0.2, 30.0),
        EpisodeSpec("Go2_Slopes_12deg_Cobbles", "go2", "bench_01_slopes_rough", 2.2, 0.0, 0.0, 35.0),
        EpisodeSpec("Go2_Negative_Trench_045m", "go2", "bench_03_negative_obstacles", 2.8, 0.0, 0.0, 40.0),
        EpisodeSpec("Go2_Dynamic_Clutter_Slope", "go2", "bench_04_dynamic_clutter", 2.6, 0.0, 0.0, 35.0),
    ]

    print(f"[mujoco-bench] Python={py_bin} | Docker={image} | Running {len(episodes)} episodes...")
    records = []
    for ep in episodes:
        print(f"\n>>> Running {ep.name} ({ep.robot} / {ep.scene} -> ({ep.goal_x}, {ep.goal_y}))...")
        rec = run_episode(repo_dir, image, py_bin, ep)
        records.append(rec)
        status = "SUCCEEDED" if rec["succeeded"] else "FAILED"
        print(
            f"<<< {ep.name}: {status} in {rec['elapsed_sec']:.2f}s | "
            f"final={rec['final_pos']} | min_z={rec['min_z_m']:.3f}m | "
            f"max_tilt={rec['max_tilt_deg']:.1f}deg | fell={rec['fell']} | recoveries={rec['recoveries']}"
        )

    n_ok = sum(1 for r in records if r["succeeded"])
    n_fall = sum(1 for r in records if r["fell"])
    summary = {
        "episodes_total": len(records),
        "episodes_succeeded": n_ok,
        "episodes_fell": n_fall,
        "success_rate_pct": round(100.0 * n_ok / len(records), 1),
        "fall_rate_pct": round(100.0 * n_fall / len(records), 1),
        "episodes": records,
    }
    json_out.write_text(json.dumps(summary, indent=2) + "\n")

    lines = [
        f"# MuJoCo 3.x Closed-Loop RL Physics Benchmark ({len(records)} Episodes)",
        "",
        f"- **Success Rate**: {n_ok}/{len(records)} ({summary['success_rate_pct']:.1f}%)",
        f"- **Fall Rate**: {n_fall}/{len(records)} ({summary['fall_rate_pct']:.1f}%)",
        "",
        "| Episode | Robot | MuJoCo Scene | Goal | Status | Elapsed | Final Pose (`x, y, z`) | Min `z` | Max Tilt | Recoveries |",
        "| :--- | :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
    ]
    for r in records:
        st_lbl = "**SUCCEEDED**" if r["succeeded"] else "FAILED"
        gx, gy, _ = r["goal"]
        fx, fy, fz = r["final_pos"]
        lines.append(
            f"| **{r['name']}** | {r['robot'].upper()} | `{r['scene']}` | `({gx:.1f}, {gy:.1f})` | "
            f"{st_lbl} | `{r['elapsed_sec']:.2f} s` | `({fx:+.2f}, {fy:+.2f}, {fz:.3f} m)` | "
            f"`{r['min_z_m']:.3f} m` | `{r['max_tilt_deg']:.1f}°` | `{r['recoveries']}` |"
        )
    md_out.write_text("\n".join(lines) + "\n")
    print(f"\nSaved {json_out} and {md_out}")
    return 0 if n_fall == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
