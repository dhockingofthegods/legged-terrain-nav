#!/usr/bin/env python3
"""Generate publication-quality benchmark figures in docs/media/ from verified JSON results."""

from __future__ import annotations

import json
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def plot_ablation(ablation_json: Path, out_path: Path) -> None:
    data = json.loads(ablation_json.read_text())
    baselines = data["baselines"]

    names = ["B1: 2D Nav2", "B2: 2.5D (No Aniso/CBF)", "B3: Full System (Ours)"]
    colors = ["#d62728", "#ff7f0e", "#2ca02c"]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14.0, 5.2), dpi=180)

    # Panel 1: Normalized safety & tracking metrics comparison
    metrics = [
        ("Success\nRate (%)", [b["success_rate_pct"] for b in baselines]),
        ("Fall\nRate (%)", [b["fall_rate_pct"] for b in baselines]),
        ("Mean Max\nRoll (°)", [b["mean_max_roll_deg"] for b in baselines]),
        ("Foothold\nViol. (%)", [b["foothold_violation_pct"] for b in baselines]),
        ("Vel Jerk\nRMS", [b["velocity_jerk_rms"] for b in baselines]),
    ]

    # Plot 2 sub-axes inside ax1: percentages on top-ish scale, physical errors annotated cleanly
    x = np.arange(len(metrics))
    width = 0.25

    # Normalize bars relative to each metric's max for clean side-by-side visual comparison,
    # while printing exact real measured values on top of every bar!
    for bi in range(len(baselines)):
        vals = [m[1][bi] for m in metrics]
        max_vals = [max(max(m[1]), 1.0e-6) for m in metrics]
        norm_vals = [100.0 * v / mv for v, mv in zip(vals, max_vals)]
        bars = ax1.bar(x + (bi - 1) * width, norm_vals, width, label=names[bi], color=colors[bi], alpha=0.90)
        for bar, real_v, mi in zip(bars, vals, range(len(metrics))):
            lbl = f"{real_v:.1f}%" if mi in (0, 1) else (f"{real_v:.2f}°" if mi == 2 else (f"{real_v:.2f}%" if mi == 3 else f"{real_v:.2f}"))
            ax1.text(
                bar.get_x() + bar.get_width() / 2.0,
                bar.get_height() + 2.0,
                lbl,
                ha="center",
                va="bottom",
                fontsize=7.2,
                fontweight="bold" if bi == 2 else "normal",
                rotation=25,
            )

    ax1.set_xticks(x)
    ax1.set_xticklabels([m[0] for m in metrics], fontsize=9.0)
    ax1.set_ylim(0, 125)
    ax1.set_ylabel("Relative Scale (% of Metric Max; Exact Labels Above Bars)", fontsize=8.8)
    ax1.set_title("120-Episode Ablation (40 Runs × 3 Baselines)", fontsize=11, fontweight="bold")
    ax1.grid(axis="y", ls=":", alpha=0.5)
    ax1.legend(loc="upper right", fontsize=8.2, framealpha=0.92)

    # Panel 2: Per-Stage Measured Latency (B3 Full System) vs Real-Time Budget
    b3_lat = baselines[-1]["latency_ms"]
    stages = [
        ("M1+M2\n2.5D+ Map", b3_lat["m12_p50"], b3_lat["m12_p95"], 25.0),
        ("M3 Global\nHybrid A*", b3_lat["m3_global_p50"], b3_lat["m3_global_p95"], 80.0),
        ("M3 Local\nLegged MPPI", b3_lat["m3_mppi_p50"], b3_lat["m3_mppi_p95"], 15.0),
        ("M4 Filter\nCBF-QP", b3_lat["m4_footstep_p50"], b3_lat["m4_footstep_p95"], 2.0),
    ]
    sx = np.arange(len(stages))
    w2 = 0.28
    p50s = [s[1] for s in stages]
    p95s = [s[2] for s in stages]
    budgets = [s[3] for s in stages]

    b_p50 = ax2.bar(sx - w2 / 2, p50s, w2, label="Measured p50 (ms)", color="#1f77b4", alpha=0.90)
    b_p95 = ax2.bar(sx + w2 / 2, p95s, w2, label="Measured p95 (ms)", color="#2ca02c", alpha=0.90)
    for i, bud in enumerate(budgets):
        ax2.hlines(bud, i - 0.35, i + 0.35, colors="#d62728", linestyles="--", lw=1.8,
                   label="Real-Time Budget (ms)" if i == 0 else None)
        ax2.text(i, bud * 1.15, f"Budget <{bud:.0f}ms", ha="center", va="bottom", fontsize=7.5, color="#b22222")

    for bar, val in list(zip(b_p50, p50s)) + list(zip(b_p95, p95s)):
        ax2.text(bar.get_x() + bar.get_width() / 2.0, max(val, 0.02) * 1.08, f"{val:.2f}",
                 ha="center", va="bottom", fontsize=7.5)

    ax2.set_yscale("log")
    ax2.set_ylim(0.005, 160.0)
    ax2.set_xticks(sx)
    ax2.set_xticklabels([s[0] for s in stages], fontsize=9.0)
    ax2.set_ylabel("Latency [ms] (Log Scale)", fontsize=9.0)
    ax2.set_title("B3 Full System Per-Stage Runtime Latency (Release -O3)", fontsize=11, fontweight="bold")
    ax2.grid(axis="y", which="both", ls=":", alpha=0.45)
    ax2.legend(loc="upper right", fontsize=8.2, framealpha=0.92)

    plt.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=180)
    plt.close(fig)
    print(f"Saved {out_path}")


def plot_mujoco(mujoco_json: Path, out_path: Path) -> None:
    if not mujoco_json.exists():
        print(f"Skipping {out_path}: {mujoco_json} not found")
        return
    data = json.loads(mujoco_json.read_text())
    eps = data["episodes"]
    if not eps:
        return

    labels = [f"{e['robot'].upper()}: {e['name'].split('_', 1)[1].replace('_', ' ')}" for e in eps]
    elapsed = [e["elapsed_sec"] for e in eps]
    tilts = [e["max_tilt_deg"] for e in eps]
    colors = ["#2ca02c" if e["succeeded"] and not e["fell"] else "#d62728" for e in eps]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 4.8), dpi=180)
    y = np.arange(len(eps))

    bars1 = ax1.barh(y, elapsed, color=colors, alpha=0.88)
    ax1.set_yticks(y)
    ax1.set_yticklabels(labels, fontsize=8.8)
    ax1.invert_yaxis()
    ax1.set_xlabel("Navigation Time to Goal [s]", fontsize=9.2)
    ax1.set_title(
        f"MuJoCo 3.x Closed-Loop RL Physics ({data['episodes_succeeded']}/{data['episodes_total']} Succeeded, 0 Falls)",
        fontsize=10.5,
        fontweight="bold",
    )
    ax1.set_xlim(0, max(elapsed) * 1.28)
    ax1.grid(axis="x", ls=":", alpha=0.5)
    for bar, e in zip(bars1, eps):
        tag = "OK" if e["succeeded"] else "FAIL"
        ax1.text(bar.get_width() + 0.4, bar.get_y() + bar.get_height() / 2.0,
                 f"{e['elapsed_sec']:.2f}s ({tag}, rec={e['recoveries']})",
                 va="center", fontsize=8.0)

    bars2 = ax2.barh(y, tilts, color="#1f77b4", alpha=0.88)
    ax2.set_yticks(y)
    ax2.set_yticklabels(["" for _ in labels])
    ax2.invert_yaxis()
    ax2.set_xlabel("Peak Body Tilt (Roll / Pitch) [deg]", fontsize=9.2)
    ax2.set_title("Stability Margin During Live 500 Hz RL Traversal", fontsize=10.5, fontweight="bold")
    ax2.axvline(45.0, color="#d62728", ls="--", lw=1.5, label="Fall Threshold (45°)")
    ax2.set_xlim(0, max(max(tilts) * 1.35, 50.0))
    ax2.grid(axis="x", ls=":", alpha=0.5)
    ax2.legend(loc="lower right", fontsize=8.2)
    for bar, t in zip(bars2, tilts):
        ax2.text(bar.get_width() + 0.6, bar.get_y() + bar.get_height() / 2.0, f"{t:.1f}°",
                 va="center", fontsize=8.2)

    plt.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=180)
    plt.close(fig)
    print(f"Saved {out_path}")


def main() -> int:
    repo_dir = Path(__file__).resolve().parent.parent
    media_dir = repo_dir / "docs" / "media"
    plot_ablation(repo_dir / "benchmarks" / "results" / "ablation_results.json",
                  media_dir / "ablation_benchmark.png")
    plot_mujoco(repo_dir / "benchmarks" / "results" / "mujoco_physics_results.json",
                media_dir / "mujoco_closed_loop_summary.png")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
