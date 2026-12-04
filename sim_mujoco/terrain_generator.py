#!/usr/bin/env python3
"""Generates MuJoCo MJCF benchmark scenes for Unitree G1 (humanoid) and Go2 (quadruped)."""

import argparse
import os
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np


REPO_SIM_DIR = Path(__file__).resolve().parent
UNITREE_MUJOCO_DIR = Path(
    os.environ.get("UNITREE_MUJOCO_DIR", str(Path.home() / "unitree_mujoco"))
).expanduser()
MUJOCO_MENAGERIE_DIR = Path(
    os.environ.get("MUJOCO_MENAGERIE_DIR", str(Path.home() / "mujoco_menagerie"))
).expanduser()

G1_12DOF_XML = REPO_SIM_DIR / "models" / "robots" / "g1_12dof.xml"
G1_23DOF_XML = UNITREE_MUJOCO_DIR / "unitree_robots" / "g1" / "g1_23dof.xml"
G1_MESHDIR = str(UNITREE_MUJOCO_DIR / "unitree_robots" / "g1" / "meshes")

GO2_MENAGERIE_XML = MUJOCO_MENAGERIE_DIR / "unitree_go2" / "go2.xml"
GO2_MENAGERIE_MESHDIR = str(MUJOCO_MENAGERIE_DIR / "unitree_go2" / "assets")
GO2_UNITREE_XML = UNITREE_MUJOCO_DIR / "unitree_robots" / "go2" / "go2.xml"
GO2_UNITREE_MESHDIR = str(UNITREE_MUJOCO_DIR / "unitree_robots" / "go2" / "assets")


def get_robot_spec(robot: str) -> dict:
    """Returns MJCF include path, absolute meshdir, and nominal spawn height."""
    robot = robot.lower()
    if robot == "g1":
        xml_path = G1_12DOF_XML if G1_12DOF_XML.exists() else G1_23DOF_XML
        return {
            "name": "g1",
            "xml_path": str(xml_path),
            "meshdir": G1_MESHDIR,
            "spawn_z": 0.793,
        }
    if robot == "go2":
        if GO2_MENAGERIE_XML.exists():
            return {
                "name": "go2",
                "xml_path": str(GO2_MENAGERIE_XML),
                "meshdir": GO2_MENAGERIE_MESHDIR,
                "spawn_z": 0.42,
            }
        return {
            "name": "go2",
            "xml_path": str(GO2_UNITREE_XML),
            "meshdir": GO2_UNITREE_MESHDIR,
            "spawn_z": 0.42,
        }
    raise ValueError(f"Unsupported robot type: {robot}")


def euler_to_quat(roll: float, pitch: float, yaw: float) -> str:
    cr, sr = np.cos(roll * 0.5), np.sin(roll * 0.5)
    cp, sp = np.cos(pitch * 0.5), np.sin(pitch * 0.5)
    cy, sy = np.cos(yaw * 0.5), np.sin(yaw * 0.5)
    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return f"{qw:.6f} {qx:.6f} {qy:.6f} {qz:.6f}"


def create_base_scene(robot: str = "g1", floor_enabled: bool = True) -> tuple[ET.ElementTree, ET.Element]:
    spec = get_robot_spec(robot)
    root = ET.Element("mujoco", {"model": f"{spec['name']}_terrain_benchmark"})
    # <include> must precede <compiler meshdir=.../> so absolute meshdir overrides relative include defaults
    ET.SubElement(root, "include", {"file": spec["xml_path"]})
    ET.SubElement(root, "compiler", {"angle": "radian", "meshdir": spec["meshdir"]})
    ET.SubElement(root, "option", {"timestep": "0.002", "gravity": "0 0 -9.81"})

    visual = ET.SubElement(root, "visual")
    ET.SubElement(visual, "headlight", {"diffuse": "0.65 0.65 0.65", "ambient": "0.35 0.35 0.35"})
    ET.SubElement(visual, "global", {"offwidth": "320", "offheight": "240"})

    asset = ET.SubElement(root, "asset")
    ET.SubElement(
        asset,
        "texture",
        {
            "type": "2d",
            "name": "groundplane",
            "builtin": "checker",
            "mark": "edge",
            "rgb1": "0.22 0.28 0.34",
            "rgb2": "0.14 0.18 0.22",
            "markrgb": "0.8 0.8 0.8",
            "width": "300",
            "height": "300",
        },
    )
    ET.SubElement(
        asset,
        "material",
        {
            "name": "groundplane",
            "texture": "groundplane",
            "texuniform": "true",
            "texrepeat": "8 8",
            "reflectance": "0.12",
        },
    )

    worldbody = ET.SubElement(root, "worldbody")
    ET.SubElement(worldbody, "light", {"pos": "0 0 4.5", "dir": "0 0 -1", "directional": "true"})
    if floor_enabled:
        ET.SubElement(
            worldbody,
            "geom",
            {"name": "floor", "type": "plane", "size": "0 0 0.05", "material": "groundplane"},
        )
    return ET.ElementTree(root), worldbody


def add_box(
    worldbody: ET.Element,
    name: str,
    pos: tuple[float, float, float],
    size_full: tuple[float, float, float],
    euler: tuple[float, float, float] = (0.0, 0.0, 0.0),
    rgba: str = "0.55 0.45 0.35 1",
    visual_only: bool = False,
) -> ET.Element:
    attrs = {
        "name": name,
        "type": "box",
        "pos": f"{pos[0]:.4f} {pos[1]:.4f} {pos[2]:.4f}",
        "size": f"{0.5 * size_full[0]:.4f} {0.5 * size_full[1]:.4f} {0.5 * size_full[2]:.4f}",
        "quat": euler_to_quat(*euler),
        "rgba": rgba,
    }
    if visual_only:
        attrs["contype"] = "0"
        attrs["conaffinity"] = "0"
    return ET.SubElement(worldbody, "geom", attrs)


def build_bench_00_flat(out_dir: Path, robot: str = "g1") -> Path:
    """Clean flat arena with non-colliding 1 m visual distance markers along +X."""
    tree, wb = create_base_scene(robot=robot)
    for xm in [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0]:
        add_box(
            wb,
            f"marker_x_{int(xm)}m",
            (xm, 0.0, 0.0005),
            (0.05, 2.2, 0.001),
            rgba="0.90 0.72 0.20 0.85" if int(xm) % 2 == 0 else "0.45 0.78 0.90 0.75",
            visual_only=True,
        )
    out = out_dir / "bench_00_flat.xml"
    ET.indent(tree, space="  ")
    tree.write(out, encoding="unicode")
    return out


def build_bench_01_slopes_rough(out_dir: Path, robot: str = "g1") -> Path:
    """Flat launchpad (-0.5..1.2 m), flush-entry 12 deg ramp + plateau + rough stones."""
    tree, wb = create_base_scene(robot=robot)
    add_box(wb, "ramp_12deg", (2.6, 0.0, 0.243), (2.8, 3.0, 0.10), (0.0, -0.21, 0.0), "0.45 0.55 0.42 1")
    add_box(wb, "plateau_mid", (4.7, 0.0, 0.524), (1.8, 3.0, 0.12), (0.0, 0.0, 0.0), "0.45 0.55 0.42 1")
    rng = np.random.default_rng(7)
    tan_ramp = np.tan(0.21)
    for i in range(18):
        bx = float(rng.uniform(1.5, 5.2))
        by = float(rng.uniform(-1.1, 1.1))
        bh = float(rng.uniform(0.012, 0.022))
        if bx < 1.25:
            z_surf = 0.0
            base_pitch = 0.0
        elif bx <= 3.95:
            z_surf = (bx - 1.20) * tan_ramp
            base_pitch = -0.21
        else:
            z_surf = 0.584
            base_pitch = 0.0
        stone_euler = (
            float(rng.uniform(-0.04, 0.04)),
            base_pitch + float(rng.uniform(-0.05, 0.05)),
            float(rng.uniform(-0.5, 0.5)),
        )
        ET.SubElement(
            wb,
            "geom",
            {
                "name": f"rough_stone_{i}",
                "type": "ellipsoid",
                "pos": f"{bx:.4f} {by:.4f} {z_surf:.4f}",
                "size": f"0.1400 0.1400 {bh:.4f}",
                "quat": euler_to_quat(*stone_euler),
                "rgba": "0.58 0.52 0.46 1",
            },
        )
    out = out_dir / "bench_01_slopes_rough.xml"
    ET.indent(tree, space="  ")
    tree.write(out, encoding="unicode")
    return out


def build_bench_02_stairs_platforms(out_dir: Path, robot: str = "g1") -> Path:
    """Flat launchpad (-0.5..1.2 m), then 5-step staircase and elevated platform."""
    tree, wb = create_base_scene(robot=robot)
    num_stairs = 5
    tread = 0.34
    rise = 0.13
    start_x = 1.20
    for i in range(num_stairs):
        cx = start_x + (i + 0.5) * tread
        cz = (i + 0.5) * rise
        add_box(wb, f"stair_up_{i}", (cx, 0.0, cz), (tread, 2.0, rise), rgba="0.65 0.50 0.35 1")
    plat_x = start_x + num_stairs * tread + 0.90
    add_box(wb, "top_platform", (plat_x, 0.0, num_stairs * rise * 0.5), (1.8, 2.2, num_stairs * rise), rgba="0.55 0.55 0.60 1")
    out = out_dir / "bench_02_stairs_platforms.xml"
    ET.indent(tree, space="  ")
    tree.write(out, encoding="unicode")
    return out


def build_bench_03_negative_obstacles(out_dir: Path, robot: str = "g1") -> Path:
    """Raised deck at z = 0.0 with a 0.45 m deep negative trench [1.2..2.0] x [-0.65..0.65]."""
    tree, wb = create_base_scene(robot=robot, floor_enabled=False)
    ET.SubElement(
        wb,
        "geom",
        {"name": "pit_bottom", "type": "plane", "pos": "0 0 -0.45", "size": "0 0 0.05", "rgba": "0.25 0.12 0.12 1"},
    )
    add_box(wb, "deck_west", (-1.3, 0.0, -0.225), (5.0, 5.0, 0.45), rgba="0.32 0.36 0.42 1")
    add_box(wb, "deck_east", (4.5, 0.0, -0.225), (5.0, 5.0, 0.45), rgba="0.32 0.36 0.42 1")
    add_box(wb, "deck_north", (1.6, 1.55, -0.225), (0.8, 1.8, 0.45), rgba="0.32 0.36 0.42 1")
    add_box(wb, "deck_south", (1.6, -1.55, -0.225), (0.8, 1.8, 0.45), rgba="0.32 0.36 0.42 1")
    out = out_dir / "bench_03_negative_obstacles.xml"
    ET.indent(tree, space="  ")
    tree.write(out, encoding="unicode")
    return out


def build_bench_04_dynamic_clutter(out_dir: Path, robot: str = "g1") -> Path:
    """Gentle slope starting at x = 1.0 m with a dynamic oscillating box obstacle at x = 1.8 m."""
    tree, wb = create_base_scene(robot=robot)
    add_box(wb, "mild_slope", (2.8, 0.0, 0.130), (3.6, 5.0, 0.10), (0.0, -0.10, 0.0), "0.42 0.50 0.45 1")
    dyn = ET.SubElement(wb, "body", {"name": "dynamic_obstacle", "pos": "1.8 0.0 0.43"})
    ET.SubElement(dyn, "joint", {"name": "dyn_y_slide", "type": "slide", "axis": "0 1 0", "limited": "true", "range": "-1.4 1.4"})
    ET.SubElement(dyn, "geom", {"name": "dyn_box", "type": "box", "size": "0.20 0.20 0.35", "rgba": "0.85 0.25 0.20 1"})
    out = out_dir / "bench_04_dynamic_clutter.xml"
    ET.indent(tree, space="  ")
    tree.write(out, encoding="unicode")
    return out


def generate_all(out_dir: Path, robot: str = "g1") -> list[Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    return [
        build_bench_00_flat(out_dir, robot=robot),
        build_bench_01_slopes_rough(out_dir, robot=robot),
        build_bench_02_stairs_platforms(out_dir, robot=robot),
        build_bench_03_negative_obstacles(out_dir, robot=robot),
        build_bench_04_dynamic_clutter(out_dir, robot=robot),
    ]


def main() -> int:
    global UNITREE_MUJOCO_DIR, MUJOCO_MENAGERIE_DIR
    global G1_23DOF_XML, G1_MESHDIR
    global GO2_MENAGERIE_XML, GO2_MENAGERIE_MESHDIR, GO2_UNITREE_XML, GO2_UNITREE_MESHDIR

    parser = argparse.ArgumentParser(description="Generate MuJoCo terrain scenes for G1 and Go2.")
    parser.add_argument("--robot", choices=["g1", "go2", "all"], default="all")
    parser.add_argument(
        "--unitree-mujoco-dir",
        type=Path,
        default=None,
        help="Path to unitree_mujoco checkout (overrides UNITREE_MUJOCO_DIR).",
    )
    parser.add_argument(
        "--mujoco-menagerie-dir",
        type=Path,
        default=None,
        help="Path to mujoco_menagerie checkout (overrides MUJOCO_MENAGERIE_DIR).",
    )
    args = parser.parse_args()

    if args.unitree_mujoco_dir is not None:
        UNITREE_MUJOCO_DIR = args.unitree_mujoco_dir.expanduser()
    if args.mujoco_menagerie_dir is not None:
        MUJOCO_MENAGERIE_DIR = args.mujoco_menagerie_dir.expanduser()

    G1_23DOF_XML = UNITREE_MUJOCO_DIR / "unitree_robots" / "g1" / "g1_23dof.xml"
    G1_MESHDIR = str(UNITREE_MUJOCO_DIR / "unitree_robots" / "g1" / "meshes")
    GO2_MENAGERIE_XML = MUJOCO_MENAGERIE_DIR / "unitree_go2" / "go2.xml"
    GO2_MENAGERIE_MESHDIR = str(MUJOCO_MENAGERIE_DIR / "unitree_go2" / "assets")
    GO2_UNITREE_XML = UNITREE_MUJOCO_DIR / "unitree_robots" / "go2" / "go2.xml"
    GO2_UNITREE_MESHDIR = str(UNITREE_MUJOCO_DIR / "unitree_robots" / "go2" / "assets")

    models_dir = REPO_SIM_DIR / "models"
    robots = ["g1", "go2"] if args.robot == "all" else [args.robot]
    generated: list[Path] = []
    for r in robots:
        generated.extend(generate_all(models_dir / r, robot=r))
    # Preserve top-level models/bench_*.xml pointing to G1 for backward compatibility
    if "g1" in robots:
        generated.extend(generate_all(models_dir, robot="g1"))

    for p in generated:
        print(f"Generated MJCF: {p}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
