#!/usr/bin/env python3
"""Closed-loop 500 Hz MuJoCo simulator (Unitree G1 & Go2) + Interactive GUI & ROS 2 TF/Sensor Bridge."""

from __future__ import annotations

import argparse
from contextlib import nullcontext
from pathlib import Path
import select
import socket
import struct
import sys
import time
from typing import Optional
import numpy as np

try:
    import mujoco
except ImportError:  # Allows importing pure ROS 2 message helpers in containers without mujoco
    mujoco = None

try:
    from .sensors import SENSOR_MOUNTS, MujocoLidarSensor, MujocoRgbdSensor
except ImportError:
    try:
        from sensors import SENSOR_MOUNTS, MujocoLidarSensor, MujocoRgbdSensor
    except ImportError:
        SENSOR_MOUNTS = {
            "g1": {
                "lidar_offset": np.array([0.06, 0.0, 0.32], dtype=np.float64),
                "rgbd_offset": np.array([0.08, 0.0, 0.18], dtype=np.float64),
                "rgbd_tilt_deg": 40.0,
                "lidar_min_range": 0.40,
            },
            "go2": {
                "lidar_offset": np.array([0.20, 0.0, 0.14], dtype=np.float64),
                "rgbd_offset": np.array([0.29, 0.0, 0.04], dtype=np.float64),
                "rgbd_tilt_deg": 30.0,
                "lidar_min_range": 0.35,
            },
        }
        MujocoLidarSensor = None
        MujocoRgbdSensor = None


def quat_to_yaw(quat_wxyz: np.ndarray) -> float:
    w, x, y, z = quat_wxyz
    return float(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


def quat_to_rpy(quat_wxyz: np.ndarray) -> tuple[float, float, float]:
    w, x, y, z = (float(v) for v in quat_wxyz)
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = float(np.arctan2(sinr, cosr))
    sinp = np.clip(2.0 * (w * y - z * x), -1.0, 1.0)
    pitch = float(np.arcsin(sinp))
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = float(np.arctan2(siny, cosy))
    return roll, pitch, yaw


def quat_to_rot_matrix(quat_wxyz: np.ndarray) -> np.ndarray:
    w, x, y, z = (float(v) for v in quat_wxyz)
    n = np.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-12:
        return np.eye(3, dtype=np.float64)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
            [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
            [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def rot_matrix_to_quat_wxyz(rot: np.ndarray) -> np.ndarray:
    tr = float(np.trace(rot))
    if tr > 0.0:
        s = 2.0 * np.sqrt(tr + 1.0)
        qw = 0.25 * s
        qx = (rot[2, 1] - rot[1, 2]) / s
        qy = (rot[0, 2] - rot[2, 0]) / s
        qz = (rot[1, 0] - rot[0, 1]) / s
    elif rot[0, 0] > rot[1, 1] and rot[0, 0] > rot[2, 2]:
        s = 2.0 * np.sqrt(1.0 + rot[0, 0] - rot[1, 1] - rot[2, 2])
        qw = (rot[2, 1] - rot[1, 2]) / s
        qx = 0.25 * s
        qy = (rot[0, 1] + rot[1, 0]) / s
        qz = (rot[0, 2] + rot[2, 0]) / s
    elif rot[1, 1] > rot[2, 2]:
        s = 2.0 * np.sqrt(1.0 + rot[1, 1] - rot[0, 0] - rot[2, 2])
        qw = (rot[0, 2] - rot[2, 0]) / s
        qx = (rot[0, 1] + rot[1, 0]) / s
        qy = 0.25 * s
        qz = (rot[1, 2] + rot[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + rot[2, 2] - rot[0, 0] - rot[1, 1])
        qw = (rot[1, 0] - rot[0, 1]) / s
        qx = (rot[0, 2] + rot[2, 0]) / s
        qy = (rot[1, 2] + rot[2, 1]) / s
        qz = 0.25 * s
    q = np.array([qw, qx, qy, qz], dtype=np.float64)
    return q / max(1e-12, float(np.linalg.norm(q)))


def wrap_angle(angle: float) -> float:
    return float((angle + np.pi) % (2.0 * np.pi) - np.pi)


def make_pointcloud2(points_xyz: np.ndarray, frame_id: str, stamp_msg):
    from sensor_msgs.msg import PointCloud2, PointField

    msg = PointCloud2()
    msg.header.stamp = stamp_msg
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = int(points_xyz.shape[0])
    msg.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * msg.width
    msg.is_dense = True
    msg.data = points_xyz.astype(np.float32).tobytes()
    return msg


def build_odom_tf_msg(pos_xyz, quat_wxyz, stamp_msg, parent_frame: str = "odom", child_frame: str = "base_link"):
    from geometry_msgs.msg import TransformStamped

    q = np.asarray(quat_wxyz, dtype=np.float64)
    q = q / max(1e-12, float(np.linalg.norm(q)))
    t = TransformStamped()
    t.header.stamp = stamp_msg
    t.header.frame_id = parent_frame
    t.child_frame_id = child_frame
    t.transform.translation.x = float(pos_xyz[0])
    t.transform.translation.y = float(pos_xyz[1])
    t.transform.translation.z = float(pos_xyz[2])
    t.transform.rotation.w = float(q[0])
    t.transform.rotation.x = float(q[1])
    t.transform.rotation.y = float(q[2])
    t.transform.rotation.z = float(q[3])
    return t


def build_static_sensor_tf_msgs(robot_type: str, stamp_msg, base_frame: str = "base_link"):
    from geometry_msgs.msg import TransformStamped

    mount = SENSOR_MOUNTS.get(robot_type, SENSOR_MOUNTS["g1"])

    tf_lidar = TransformStamped()
    tf_lidar.header.stamp = stamp_msg
    tf_lidar.header.frame_id = base_frame
    tf_lidar.child_frame_id = "lidar_link"
    tf_lidar.transform.translation.x = float(mount["lidar_offset"][0])
    tf_lidar.transform.translation.y = float(mount["lidar_offset"][1])
    tf_lidar.transform.translation.z = float(mount["lidar_offset"][2])
    tf_lidar.transform.rotation.w = 1.0

    tilt_rad = np.deg2rad(float(mount["rgbd_tilt_deg"]))
    ct, st = np.cos(tilt_rad), np.sin(tilt_rad)
    r_tilt = np.array([[ct, 0.0, st], [0.0, 1.0, 0.0], [-st, 0.0, ct]], dtype=np.float64)
    r_opt_to_body = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]], dtype=np.float64)
    q_rgbd = rot_matrix_to_quat_wxyz(r_tilt @ r_opt_to_body)

    tf_rgbd = TransformStamped()
    tf_rgbd.header.stamp = stamp_msg
    tf_rgbd.header.frame_id = base_frame
    tf_rgbd.child_frame_id = "rgbd_link"
    tf_rgbd.transform.translation.x = float(mount["rgbd_offset"][0])
    tf_rgbd.transform.translation.y = float(mount["rgbd_offset"][1])
    tf_rgbd.transform.translation.z = float(mount["rgbd_offset"][2])
    tf_rgbd.transform.rotation.w = float(q_rgbd[0])
    tf_rgbd.transform.rotation.x = float(q_rgbd[1])
    tf_rgbd.transform.rotation.y = float(q_rgbd[2])
    tf_rgbd.transform.rotation.z = float(q_rgbd[3])
    return [tf_lidar, tf_rgbd]


def build_imu_msg(quat_wxyz, ang_vel_body, world_lin_acc, stamp_msg, frame_id: str = "base_link"):
    from sensor_msgs.msg import Imu

    q = np.asarray(quat_wxyz, dtype=np.float64)
    q = q / max(1e-12, float(np.linalg.norm(q)))
    rot = quat_to_rot_matrix(q)
    specific_force_body = rot.T @ (np.array([0.0, 0.0, 9.81], dtype=np.float64) + np.asarray(world_lin_acc, dtype=np.float64))

    msg = Imu()
    msg.header.stamp = stamp_msg
    msg.header.frame_id = frame_id
    msg.orientation.w = float(q[0])
    msg.orientation.x = float(q[1])
    msg.orientation.y = float(q[2])
    msg.orientation.z = float(q[3])
    msg.angular_velocity.x = float(ang_vel_body[0])
    msg.angular_velocity.y = float(ang_vel_body[1])
    msg.angular_velocity.z = float(ang_vel_body[2])
    msg.linear_acceleration.x = float(specific_force_body[0])
    msg.linear_acceleration.y = float(specific_force_body[1])
    msg.linear_acceleration.z = float(specific_force_body[2])
    return msg


def build_joint_state_msg(joint_names, positions, velocities, stamp_msg):
    from sensor_msgs.msg import JointState

    msg = JointState()
    msg.header.stamp = stamp_msg
    msg.name = list(joint_names)
    msg.position = [float(x) for x in positions]
    msg.velocity = [float(x) for x in velocities]
    return msg


def demo_waypoint_cmd(sim_time: float) -> tuple[float, float, float]:
    """Smooth showcase trajectory: stand -> walk +X -> curve turn -> walk +X -> stop."""
    t = sim_time % 14.0
    if t < 1.0:
        return (0.0, 0.0, 0.0)
    if t < 5.5:
        return (0.5, 0.0, 0.0)
    if t < 8.5:
        return (0.4, 0.0, 0.45)
    if t < 12.0:
        return (0.5, 0.0, 0.0)
    return (0.0, 0.0, 0.0)


def parse_cmd_vel(cmd_str: Optional[str], default_cmd: tuple[float, float, float]) -> tuple[float, float, float]:
    if not cmd_str:
        return default_cmd
    parts = [float(x) for x in cmd_str.replace(",", " ").split()]
    if len(parts) != 3:
        raise ValueError(f"--cmd must have 3 floats 'vx vy wz', got: {cmd_str}")
    return (parts[0], parts[1], parts[2])


def resolve_scene_path(scene_arg: str, robot_arg: str) -> Path:
    models_dir = Path(__file__).resolve().parent.parent / "models"
    candidate = Path(scene_arg)
    if candidate.exists():
        return candidate
    if robot_arg in ("g1", "go2"):
        p_robot = models_dir / robot_arg / f"{scene_arg}.xml"
        if p_robot.exists():
            return p_robot
    p_top = models_dir / f"{scene_arg}.xml"
    if p_top.exists():
        return p_top
    raise FileNotFoundError(f"Scene '{scene_arg}' not found under {models_dir}")


def _collect_actuated_joint_meta(model):
    names, qidx, vidx = [], [], []
    for jid in range(model.njnt):
        if model.jnt_type[jid] == mujoco.mjtJoint.mjJNT_FREE:
            continue
        jname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, jid)
        if not jname or jname == "dyn_y_slide":
            continue
        names.append(jname)
        qidx.append(int(model.jnt_qposadr[jid]))
        vidx.append(int(model.jnt_dofadr[jid]))
    return names, np.asarray(qidx, dtype=np.int32), np.asarray(vidx, dtype=np.int32)


def run_headless_test(
    scene_path: Path,
    steps: int,
    policy_path: Optional[Path],
    robot_type: Optional[str],
    cmd_vel: tuple[float, float, float],
    walk_assert: bool = False,
) -> int:
    try:
        from .locomotion_policy import create_locomotion_controller, detect_robot_type, extract_foot_contacts
    except ImportError:
        from locomotion_policy import create_locomotion_controller, detect_robot_type, extract_foot_contacts

    model = mujoco.MjModel.from_xml_path(str(scene_path))
    data = mujoco.MjData(model)
    rtype = robot_type if robot_type in ("g1", "go2") else detect_robot_type(model)
    ctrl = create_locomotion_controller(model, policy_path, robot_type=rtype)
    ctrl.reset(data)
    mujoco.mj_forward(model, data)

    mount = SENSOR_MOUNTS[rtype]
    lidar = MujocoLidarSensor(model, min_range=float(mount["lidar_min_range"]))
    rgbd = MujocoRgbdSensor(model, tilt_down_deg=float(mount["rgbd_tilt_deg"]))

    dyn_jnt_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "dyn_y_slide")
    dyn_qpos_adr = int(model.jnt_qposadr[dyn_jnt_id]) if dyn_jnt_id >= 0 else -1
    dyn_dof_adr = int(model.jnt_dofadr[dyn_jnt_id]) if dyn_jnt_id >= 0 else -1

    x0 = float(data.qpos[0])
    y0 = float(data.qpos[1])
    yaw0 = quat_to_yaw(data.qpos[3:7])

    z_hist = []
    max_tilt_deg = 0.0
    yaw_accum = 0.0
    prev_yaw = yaw0
    lidar_counts = []
    rgbd_counts = []

    print(f"[sim] robot={rtype} controller={type(ctrl).__name__} scene={scene_path.name} cmd={cmd_vel} steps={steps}")
    for step in range(steps):
        if dyn_qpos_adr >= 0:
            data.qpos[dyn_qpos_adr] = 1.1 * np.sin(0.8 * data.time)

        data.ctrl[:] = ctrl.compute_torques(data, cmd_vel, swing_height=0.08, dt=model.opt.timestep)
        mujoco.mj_step(model, data)

        if np.any(~np.isfinite(data.qpos)) or np.any(~np.isfinite(data.qvel)):
            print(f"[FAIL] NaN detected in MuJoCo state at step {step}")
            rgbd.close()
            return 1

        z_now = float(data.qpos[2])
        roll, pitch, yaw = quat_to_rpy(data.qpos[3:7])
        yaw_accum += wrap_angle(yaw - prev_yaw)
        prev_yaw = yaw
        tilt_deg = max(abs(np.rad2deg(roll)), abs(np.rad2deg(pitch)))
        max_tilt_deg = max(max_tilt_deg, float(tilt_deg))
        z_hist.append(z_now)

        if step % 100 == 0 or step == steps - 1:
            pos = data.qpos[0:3].copy()
            rot = quat_to_rot_matrix(data.qpos[3:7])
            l_pts = lidar.scan(data, pos + rot @ mount["lidar_offset"], rot, world_frame=True)
            d_pts, _ = rgbd.capture_cloud(data, pos + rot @ mount["rgbd_offset"], rot)
            contacts = extract_foot_contacts(model, data, robot_type=rtype)
            lidar_counts.append(len(l_pts))
            rgbd_counts.append(len(d_pts))
            print(
                f"  step={step:4d} t={data.time:.2f}s pos=({pos[0]:+.2f},{pos[1]:+.2f},{pos[2]:.3f}) "
                f"rpy=({np.rad2deg(roll):+.1f},{np.rad2deg(pitch):+.1f},{np.rad2deg(yaw):+.1f})deg "
                f"lidar={len(l_pts)} rgbd={len(d_pts)} contacts={contacts['num_contacts']}"
            )

    rgbd.close()
    min_z = float(min(z_hist))
    disp_x = float(data.qpos[0] - x0)
    disp_xy = float(np.hypot(data.qpos[0] - x0, data.qpos[1] - y0))
    z_floor = 0.60 if rtype == "g1" else 0.22

    if min(lidar_counts) == 0:
        print("[FAIL] LiDAR produced 0 points")
        return 1
    if min_z < z_floor:
        print(f"[FAIL] Robot collapsed: min_z={min_z:.3f}m < {z_floor:.3f}m")
        return 1

    if walk_assert:
        if max_tilt_deg > 28.0:
            print(f"[FAIL] Excessive body tilt: max_tilt={max_tilt_deg:.1f} deg")
            return 1
        if abs(cmd_vel[0]) > 0.2 and abs(cmd_vel[2]) < 0.1 and disp_x < 1.0:
            print(f"[FAIL] Insufficient forward displacement: dx={disp_x:.3f} m")
            return 1
        if abs(cmd_vel[2]) > 0.2 and abs(yaw_accum) < 0.7:
            print(f"[FAIL] Insufficient yaw turn: yaw_accum={yaw_accum:.3f} rad")
            return 1

    print(
        f"[PASS] {rtype} {scene_path.name}: {steps} steps, min_z={min_z:.3f}m, final_z={z_hist[-1]:.3f}m, "
        f"dx={disp_x:+.2f}m, dxy={disp_xy:.2f}m, yaw_accum={yaw_accum:+.2f}rad, max_tilt={max_tilt_deg:.1f}deg"
    )
    return 0


class _NonBlockingStdin:
    def __init__(self) -> None:
        self.enabled = sys.stdin.isatty()
        self._old_settings = None

    def __enter__(self):
        if self.enabled:
            import termios
            import tty

            fd = sys.stdin.fileno()
            self._old_settings = termios.tcgetattr(fd)
            tty.setcbreak(fd)
        return self

    def __exit__(self, exc_type, exc, tb):
        if self.enabled and self._old_settings is not None:
            import termios

            termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, self._old_settings)

    def poll_key(self) -> Optional[str]:
        if not self.enabled:
            return None
        rlist, _, _ = select.select([sys.stdin], [], [], 0.0)
        if rlist:
            return sys.stdin.read(1)
        return None


def run_gui_viewer(
    scene_path: Path,
    policy_path: Optional[Path],
    robot_type: Optional[str],
    initial_cmd: tuple[float, float, float],
    demo_waypoints: bool,
    max_duration: float = 0.0,
) -> int:
    import importlib
    mj_viewer = importlib.import_module("mujoco.viewer")

    try:
        from .locomotion_policy import (
            create_locomotion_controller,
            detect_robot_type,
            extract_foot_contacts,
            get_root_body_name,
        )
    except ImportError:
        from locomotion_policy import (
            create_locomotion_controller,
            detect_robot_type,
            extract_foot_contacts,
            get_root_body_name,
        )

    model = mujoco.MjModel.from_xml_path(str(scene_path))
    data = mujoco.MjData(model)
    rtype = robot_type if robot_type in ("g1", "go2") else detect_robot_type(model)
    ctrl = create_locomotion_controller(model, policy_path, robot_type=rtype)
    ctrl.reset(data)
    mujoco.mj_forward(model, data)

    root_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, get_root_body_name(model))
    dyn_jnt_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "dyn_y_slide")
    dyn_qpos_adr = int(model.jnt_qposadr[dyn_jnt_id]) if dyn_jnt_id >= 0 else -1
    dyn_dof_adr = int(model.jnt_dofadr[dyn_jnt_id]) if dyn_jnt_id >= 0 else -1

    vx, vy, wz = initial_cmd
    print(
        f"[GUI] robot={rtype} controller={type(ctrl).__name__} scene={scene_path.name} "
        f"demo_waypoints={demo_waypoints}"
    )
    print(
        "[GUI Controls] w/s: vx +/-0.15 | a/d: vy +/-0.15 | q/e: wz +/-0.25 | "
        "SPACE: stop | r: reset | x: quit"
    )

    dt = float(model.opt.timestep)
    step_count = 0
    t_wall_start = time.perf_counter()

    with mj_viewer.launch_passive(model, data) as viewer, _NonBlockingStdin() as kb:
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        viewer.cam.trackbodyid = max(1, root_id)
        viewer.cam.distance = 2.6 if rtype == "g1" else 1.8
        viewer.cam.elevation = -20.0
        viewer.cam.azimuth = 135.0
        viewer.sync()

        while viewer.is_running():
            loop_t0 = time.perf_counter()
            if max_duration > 0.0 and (loop_t0 - t_wall_start) >= max_duration:
                break

            key = kb.poll_key()
            if key is not None:
                if key == "x":
                    break
                elif key == "r":
                    ctrl.reset(data)
                    mujoco.mj_forward(model, data)
                    step_count = 0
                elif key == " ":
                    vx, vy, wz = 0.0, 0.0, 0.0
                    demo_waypoints = False
                elif key == "w":
                    vx = float(np.clip(vx + 0.15, -0.6, 1.0))
                    demo_waypoints = False
                elif key == "s":
                    vx = float(np.clip(vx - 0.15, -0.6, 1.0))
                    demo_waypoints = False
                elif key == "a":
                    vy = float(np.clip(vy + 0.15, -0.5, 0.5))
                    demo_waypoints = False
                elif key == "d":
                    vy = float(np.clip(vy - 0.15, -0.5, 0.5))
                    demo_waypoints = False
                elif key == "q":
                    wz = float(np.clip(wz + 0.25, -1.0, 1.0))
                    demo_waypoints = False
                elif key == "e":
                    wz = float(np.clip(wz - 0.25, -1.0, 1.0))
                    demo_waypoints = False

            cmd_now = demo_waypoint_cmd(data.time) if demo_waypoints else (vx, vy, wz)
            if dyn_qpos_adr >= 0:
                data.qpos[dyn_qpos_adr] = 1.1 * np.sin(0.8 * data.time)

            data.ctrl[:] = ctrl.compute_torques(data, cmd_now, swing_height=0.08, dt=dt)
            mujoco.mj_step(model, data)
            step_count += 1

            if step_count % 8 == 0:
                viewer.sync()

            if step_count % 500 == 0:
                pos = data.qpos[0:3]
                r, p, y = quat_to_rpy(data.qpos[3:7])
                contacts = extract_foot_contacts(model, data, robot_type=rtype)
                print(
                    f"[t={data.time:5.1f}s] pos=({pos[0]:+.2f},{pos[1]:+.2f},{pos[2]:.3f}) "
                    f"rpy=({np.rad2deg(r):+.1f},{np.rad2deg(p):+.1f},{np.rad2deg(y):+.1f}) "
                    f"cmd=({cmd_now[0]:+.2f},{cmd_now[1]:+.2f},{cmd_now[2]:+.2f}) "
                    f"contacts={contacts['num_contacts']}"
                )

            elapsed = time.perf_counter() - loop_t0
            if elapsed < dt:
                time.sleep(dt - elapsed)
    return 0


def run_ros2_bridge(
    scene_path: Path,
    policy_path: Optional[Path],
    robot_type: Optional[str],
    initial_cmd: tuple[float, float, float],
    with_gui: bool = False,
) -> int:
    try:
        import rclpy
        from rclpy.node import Node
        import tf2_ros
        from geometry_msgs.msg import PointStamped, Twist
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import Imu, JointState, PointCloud2
        from terrain_nav_msgs.msg import TerrainHints
    except ImportError as exc:
        print(
            f"[ERROR] ROS 2 packages unavailable in current Python ({exc}).\n"
            "  For interactive 3D MuJoCo GUI without ROS 2, pass '--gui' using your MuJoCo Python environment (e.g., python3).\n"
            "  For full ROS 2 navigation stack, source ROS 2 Humble with terrain_nav_msgs first."
        )
        return 1

    try:
        from .locomotion_policy import (
            create_locomotion_controller,
            detect_robot_type,
            extract_foot_contacts,
            get_root_body_name,
        )
    except ImportError:
        from locomotion_policy import (
            create_locomotion_controller,
            detect_robot_type,
            extract_foot_contacts,
            get_root_body_name,
        )

    class MujocoRos2Bridge(Node):
        def __init__(self) -> None:
            super().__init__("mujoco_g1_bridge")
            self.model = mujoco.MjModel.from_xml_path(str(scene_path))
            self.data = mujoco.MjData(self.model)
            self.rtype = robot_type if robot_type in ("g1", "go2") else detect_robot_type(self.model)
            self.ctrl = create_locomotion_controller(self.model, policy_path, robot_type=self.rtype)
            self.ctrl.reset(self.data)
            mujoco.mj_forward(self.model, self.data)

            self.mount = SENSOR_MOUNTS[self.rtype]
            self.lidar = MujocoLidarSensor(self.model, min_range=float(self.mount["lidar_min_range"]))
            self.rgbd = MujocoRgbdSensor(self.model, tilt_down_deg=float(self.mount["rgbd_tilt_deg"]))
            self.joint_names, self.joint_qidx, self.joint_vidx = _collect_actuated_joint_meta(self.model)

            self.cmd_vel = initial_cmd
            self.swing_height = 0.08
            self.prev_lin_vel_w = np.zeros(3, dtype=np.float64)

            self.create_subscription(Twist, "/cmd_vel_safe", self.on_cmd, 10)
            self.create_subscription(TerrainHints, "/navigation/terrain_hints", self.on_hints, 10)

            self.odom_pub = self.create_publisher(Odometry, "/odometry/high_rate", 20)
            self.imu_pub = self.create_publisher(Imu, "/imu/data", 20)
            self.joint_pub = self.create_publisher(JointState, "/joint_states", 20)
            self.lidar_pub = self.create_publisher(PointCloud2, "/lidar/points", 10)
            self.rgbd_pub = self.create_publisher(PointCloud2, "/rgbd/points", 10)
            self.stance_pub = self.create_publisher(PointStamped, "/foot_contacts/stance_point", 10)

            self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
            self.static_tf_broadcaster = tf2_ros.StaticTransformBroadcaster(self)
            init_stamp = self.get_clock().now().to_msg()
            self.static_tf_broadcaster.sendTransform(build_static_sensor_tf_msgs(self.rtype, init_stamp))

            self.dyn_jnt_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "dyn_y_slide")
            self.dyn_qpos_adr = int(self.model.jnt_qposadr[self.dyn_jnt_id]) if self.dyn_jnt_id >= 0 else -1
            self.step_count = 0

        def on_cmd(self, msg: Twist) -> None:
            self.cmd_vel = (msg.linear.x, msg.linear.y, msg.angular.z)

        def on_hints(self, msg: TerrainHints) -> None:
            self.swing_height = float(msg.recommended_swing_height)

        def step_physics_and_publish(self) -> None:
            if self.dyn_qpos_adr >= 0:
                self.data.qpos[self.dyn_qpos_adr] = 1.1 * np.sin(0.8 * self.data.time)
            dt = float(self.model.opt.timestep)
            self.data.ctrl[:] = self.ctrl.compute_torques(self.data, self.cmd_vel, self.swing_height, dt)
            mujoco.mj_step(self.model, self.data)
            self.step_count += 1
            stamp = self.get_clock().now().to_msg()

            if self.step_count % 2 == 0:  # 250 Hz odom + TF + IMU + joints
                pos = self.data.qpos[0:3].copy()
                quat = self.data.qpos[3:7].copy()
                rot = quat_to_rot_matrix(quat)
                lin_vel_w = self.data.qvel[0:3].copy()
                ang_vel_b = self.data.qvel[3:6].copy()
                lin_vel_b = rot.T @ lin_vel_w
                lin_acc_w = (lin_vel_w - self.prev_lin_vel_w) / (2.0 * dt)
                self.prev_lin_vel_w = lin_vel_w

                odom = Odometry()
                odom.header.stamp = stamp
                odom.header.frame_id = "odom"
                odom.child_frame_id = "base_link"
                odom.pose.pose.position.x = float(pos[0])
                odom.pose.pose.position.y = float(pos[1])
                odom.pose.pose.position.z = float(pos[2])
                odom.pose.pose.orientation.w = float(quat[0])
                odom.pose.pose.orientation.x = float(quat[1])
                odom.pose.pose.orientation.y = float(quat[2])
                odom.pose.pose.orientation.z = float(quat[3])
                odom.twist.twist.linear.x = float(lin_vel_b[0])
                odom.twist.twist.linear.y = float(lin_vel_b[1])
                odom.twist.twist.linear.z = float(lin_vel_b[2])
                odom.twist.twist.angular.x = float(ang_vel_b[0])
                odom.twist.twist.angular.y = float(ang_vel_b[1])
                odom.twist.twist.angular.z = float(ang_vel_b[2])
                odom.pose.covariance[14] = 1.0e-4
                odom.pose.covariance[21] = 1.0e-4
                odom.pose.covariance[28] = 1.0e-4
                self.odom_pub.publish(odom)
                self.tf_broadcaster.sendTransform(build_odom_tf_msg(pos, quat, stamp))
                self.imu_pub.publish(build_imu_msg(quat, ang_vel_b, lin_acc_w, stamp))
                self.joint_pub.publish(
                    build_joint_state_msg(
                        self.joint_names,
                        self.data.qpos[self.joint_qidx],
                        self.data.qvel[self.joint_vidx],
                        stamp,
                    )
                )

            if self.step_count % 25 == 0:  # 20 Hz LiDAR + RGB-D + stance foot
                pos = self.data.qpos[0:3].copy()
                rot = quat_to_rot_matrix(self.data.qpos[3:7])
                yaw = quat_to_yaw(self.data.qpos[3:7])
                l_pts_local = self.lidar.scan(self.data, pos + rot @ self.mount["lidar_offset"], rot, False)
                d_pts_world, _ = self.rgbd.capture_cloud(self.data, pos + rot @ self.mount["rgbd_offset"], rot)
                d_pts_base = (
                    ((d_pts_world - pos[None, :]) @ rot).astype(np.float32)
                    if len(d_pts_world) > 0
                    else d_pts_world
                )
                self.lidar_pub.publish(make_pointcloud2(l_pts_local, "lidar_link", stamp))
                self.rgbd_pub.publish(make_pointcloud2(d_pts_base, "base_link", stamp))

                contacts = extract_foot_contacts(self.model, self.data, robot_type=self.rtype)
                if contacts["stance_point"] is not None:
                    sp = contacts["stance_point"]
                    pt = PointStamped()
                    pt.header.stamp = stamp
                    pt.header.frame_id = "odom"
                    pt.point.x, pt.point.y, pt.point.z = float(sp[0]), float(sp[1]), float(sp[2])
                    self.stance_pub.publish(pt)

    rclpy.init()
    node = MujocoRos2Bridge()
    dt = float(node.model.opt.timestep)
    try:
        if with_gui:
            import importlib

            mj_viewer = importlib.import_module("mujoco.viewer")

            root_id = mujoco.mj_name2id(node.model, mujoco.mjtObj.mjOBJ_BODY, get_root_body_name(node.model))
            with mj_viewer.launch_passive(node.model, node.data) as viewer:
                viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
                viewer.cam.trackbodyid = max(1, root_id)
                viewer.cam.distance = 2.6 if node.rtype == "g1" else 1.8
                while viewer.is_running() and rclpy.ok():
                    t0 = time.perf_counter()
                    node.step_physics_and_publish()
                    rclpy.spin_once(node, timeout_sec=0.0)
                    if node.step_count % 8 == 0:
                        viewer.sync()
                    el = time.perf_counter() - t0
                    if el < dt:
                        time.sleep(dt - el)
        else:
            node.create_timer(dt, node.step_physics_and_publish)
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.rgbd.close()
        node.destroy_node()
        rclpy.shutdown()
    return 0


def run_relay_sim(
    scene_path: Path,
    policy_path: Optional[Path],
    robot_type: Optional[str],
    initial_cmd: tuple[float, float, float],
    relay_host: str,
    state_port: int,
    cmd_port: int,
    with_gui: bool = False,
    realtime: bool = True,
    max_duration: float = 0.0,
) -> int:
    try:
        from .locomotion_policy import (
            create_locomotion_controller,
            detect_robot_type,
            extract_foot_contacts,
            get_root_body_name,
        )
        from .relay_protocol import (
            MSG_HELLO,
            MSG_LIDAR,
            MSG_RGBD,
            MSG_STATE,
            pack_cloud,
            pack_hello,
            pack_state,
            send_frame,
            unpack_cmd_udp,
        )
    except ImportError:
        from locomotion_policy import (
            create_locomotion_controller,
            detect_robot_type,
            extract_foot_contacts,
            get_root_body_name,
        )
        from relay_protocol import (
            MSG_HELLO,
            MSG_LIDAR,
            MSG_RGBD,
            MSG_STATE,
            pack_cloud,
            pack_hello,
            pack_state,
            send_frame,
            unpack_cmd_udp,
        )

    model = mujoco.MjModel.from_xml_path(str(scene_path))
    data = mujoco.MjData(model)
    rtype = robot_type if robot_type in ("g1", "go2") else detect_robot_type(model)
    ctrl = create_locomotion_controller(model, policy_path, robot_type=rtype)
    ctrl.reset(data)
    mujoco.mj_forward(model, data)

    mount = SENSOR_MOUNTS[rtype]
    lidar = MujocoLidarSensor(model, min_range=float(mount["lidar_min_range"]))
    rgbd = MujocoRgbdSensor(model, tilt_down_deg=float(mount["rgbd_tilt_deg"]))
    joint_names, joint_qidx, joint_vidx = _collect_actuated_joint_meta(model)

    dyn_jnt_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "dyn_y_slide")
    dyn_qpos_adr = int(model.jnt_qposadr[dyn_jnt_id]) if dyn_jnt_id >= 0 else -1
    dyn_dof_adr = int(model.jnt_dofadr[dyn_jnt_id]) if dyn_jnt_id >= 0 else -1

    udp_rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp_rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    udp_rx.bind(("0.0.0.0", cmd_port))
    udp_rx.setblocking(False)

    tcp_sock: Optional[socket.socket] = None
    last_connect_try = 0.0

    def ensure_tcp_connected() -> Optional[socket.socket]:
        nonlocal tcp_sock, last_connect_try
        if tcp_sock is not None:
            return tcp_sock
        now_t = time.perf_counter()
        if now_t - last_connect_try < 0.5:
            return None
        last_connect_try = now_t
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.settimeout(1.0)
            s.connect((relay_host, state_port))
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            send_frame(s, MSG_HELLO, pack_hello(rtype, joint_names))
            tcp_sock = s
            print(f"[relay-sim] Connected to ROS 2 relay at {relay_host}:{state_port}")
            return tcp_sock
        except OSError:
            return None

    viewer_ctx = nullcontext(None)
    if with_gui:
        import importlib

        mj_viewer = importlib.import_module("mujoco.viewer")
        viewer_ctx = mj_viewer.launch_passive(model, data)

    dt = float(model.opt.timestep)
    cmd_now = initial_cmd
    swing_height = 0.08
    last_cmd_rx = time.perf_counter()
    prev_lin_vel_w = np.zeros(3, dtype=np.float64)
    step_count = 0
    min_z = float(data.qpos[2])
    max_tilt_deg = 0.0
    t_wall_start = time.perf_counter()
    next_tick = t_wall_start

    print(
        f"[relay-sim] robot={rtype} controller={type(ctrl).__name__} scene={scene_path.name} "
        f"gui={with_gui} realtime={realtime} tcp->{relay_host}:{state_port} udp<-:{cmd_port}"
    )

    import signal
    stop_requested = False

    def _on_sigterm(_signum, _frame):
        nonlocal stop_requested
        stop_requested = True

    old_sigterm = signal.signal(signal.SIGTERM, _on_sigterm)

    try:
        with viewer_ctx as viewer:
            if viewer is not None:
                root_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, get_root_body_name(model))
                viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
                viewer.cam.trackbodyid = max(1, root_id)
                viewer.cam.distance = 2.6 if rtype == "g1" else 1.8
                viewer.cam.elevation = -20.0
                viewer.cam.azimuth = 135.0
                viewer.sync()

            while not stop_requested:
                if viewer is not None and not viewer.is_running():
                    break
                now_wall = time.perf_counter()
                if max_duration > 0.0 and (now_wall - t_wall_start) >= max_duration:
                    break

                # Drain UDP queue to always apply freshest ROS 2 command
                while True:
                    try:
                        pkt, _ = udp_rx.recvfrom(256)
                        vx_u, vy_u, wz_u, sw_u = unpack_cmd_udp(pkt)
                        cmd_now = (vx_u, vy_u, wz_u)
                        swing_height = float(np.clip(sw_u, 0.05, 0.25))
                        last_cmd_rx = now_wall
                    except BlockingIOError:
                        break
                    except OSError:
                        break

                if now_wall - last_cmd_rx > 0.6:
                    cmd_now = initial_cmd

                if dyn_qpos_adr >= 0:
                    dyn_phase = 0.25 * data.time + 0.9
                    data.qpos[dyn_qpos_adr] = 1.25 * np.sin(dyn_phase)
                    if dyn_dof_adr >= 0:
                        data.qvel[dyn_dof_adr] = 1.25 * 0.25 * np.cos(dyn_phase)

                data.ctrl[:] = ctrl.compute_torques(data, cmd_now, swing_height=swing_height, dt=dt)
                mujoco.mj_step(model, data)
                step_count += 1

                r_now, p_now, y_now = quat_to_rpy(data.qpos[3:7])
                min_z = min(min_z, float(data.qpos[2]))
                max_tilt_deg = max(max_tilt_deg, float(max(abs(np.rad2deg(r_now)), abs(np.rad2deg(p_now)))))

                if viewer is not None and step_count % 8 == 0:
                    viewer.sync()

                if step_count % 500 == 0:
                    pos_s = data.qpos[0:3]
                    print(
                        f"[relay-sim t={data.time:5.1f}s] pos=({pos_s[0]:+.2f},{pos_s[1]:+.2f},{pos_s[2]:.3f}) "
                        f"min_z={min_z:.3f} max_tilt={max_tilt_deg:.1f}deg "
                        f"cmd=({cmd_now[0]:+.2f},{cmd_now[1]:+.2f},{cmd_now[2]:+.2f})",
                        flush=True,
                    )

                if step_count % 10 == 0:  # 50 Hz state + TF + odom
                    sock = ensure_tcp_connected()
                    pos = data.qpos[0:3].copy()
                    quat = data.qpos[3:7].copy()
                    lin_vel_w = data.qvel[0:3].copy()
                    ang_vel_b = data.qvel[3:6].copy()
                    lin_acc_w = (lin_vel_w - prev_lin_vel_w) / (10.0 * dt)
                    prev_lin_vel_w = lin_vel_w
                    contacts = extract_foot_contacts(model, data, robot_type=rtype)

                    if sock is not None:
                        try:
                            send_frame(
                                sock,
                                MSG_STATE,
                                pack_state(
                                    data.time,
                                    pos,
                                    quat,
                                    lin_vel_w,
                                    ang_vel_b,
                                    lin_acc_w,
                                    contacts["stance_point"],
                                    data.qpos[joint_qidx],
                                    data.qvel[joint_vidx],
                                ),
                            )
                            if step_count % 50 == 0:  # 10 Hz LiDAR + RGB-D
                                rot = quat_to_rot_matrix(quat)
                                yaw = quat_to_yaw(quat)
                                l_pts_local = lidar.scan(data, pos + rot @ mount["lidar_offset"], rot, False)
                                d_pts_world, _ = rgbd.capture_cloud(data, pos + rot @ mount["rgbd_offset"], rot)
                                d_pts_base = (
                                    ((d_pts_world - pos[None, :]) @ rot).astype(np.float32)
                                    if len(d_pts_world) > 0
                                    else d_pts_world
                                )
                                send_frame(sock, MSG_LIDAR, pack_cloud(data.time, l_pts_local))
                                send_frame(sock, MSG_RGBD, pack_cloud(data.time, d_pts_base))
                        except OSError:
                            try:
                                sock.close()
                            except OSError:
                                pass
                            tcp_sock = None

                if realtime:
                    next_tick += dt
                    rem = next_tick - time.perf_counter()
                    if rem > 0.0:
                        time.sleep(rem)
                    elif rem < -0.05:
                        next_tick = time.perf_counter()
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGTERM, old_sigterm)
        pos_f = data.qpos[0:3]
        print(
            f"[relay-sim SUMMARY] robot={rtype} t={data.time:.2f}s final_pos=({pos_f[0]:+.2f},{pos_f[1]:+.2f},{pos_f[2]:.3f}) "
            f"min_z={min_z:.3f}m max_tilt={max_tilt_deg:.1f}deg",
            flush=True,
        )
        rgbd.close()
        udp_rx.close()
        if tcp_sock is not None:
            tcp_sock.close()
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="MuJoCo Unitree G1 / Go2 Simulator & ROS 2 Bridge")
    parser.add_argument("--robot", choices=["auto", "g1", "go2"], default="auto")
    parser.add_argument("--scene", default="bench_02_stairs_platforms", help="Scene name or MJCF path")
    parser.add_argument("--policy", default="", help="Optional TorchScript .pt or ONNX .onnx policy path")
    parser.add_argument("--cmd", default="", help="Constant velocity command 'vx vy wz'")
    parser.add_argument("--gui", action="store_true", help="Open interactive 3D MuJoCo viewer")
    parser.add_argument("--ros2", action="store_true", help="Run direct in-process ROS 2 sensor/odom/TF bridge")
    parser.add_argument("--relay", action="store_true", help="Connect to Docker ROS 2 via TCP/UDP relay")
    parser.add_argument("--relay-host", default="127.0.0.1")
    parser.add_argument("--state-port", type=int, default=9870)
    parser.add_argument("--cmd-port", type=int, default=9871)
    parser.add_argument("--no-realtime", action="store_true", help="Run relay simulation without 1x sleep pacing")
    parser.add_argument("--demo-waypoints", action="store_true", help="Run automated velocity showcase in GUI")
    parser.add_argument("--headless-smoke-test", action="store_true")
    parser.add_argument("--headless-walk-test", action="store_true")
    parser.add_argument("--steps", type=int, default=0, help="Steps for headless test (default 250 smoke / 2500 walk)")
    parser.add_argument("--duration", type=float, default=0.0, help="Optional max seconds in GUI/relay mode")
    args = parser.parse_args()

    if mujoco is None:
        print("MuJoCo Python package is not installed in this environment.")
        return 1

    robot_hint = None if args.robot == "auto" else args.robot
    scene_path = resolve_scene_path(args.scene, args.robot)
    if robot_hint is None and "go2" in str(scene_path):
        robot_hint = "go2"

    policy_path = Path(args.policy) if args.policy else None

    if args.headless_smoke_test:
        cmd = parse_cmd_vel(args.cmd, (0.0, 0.0, 0.0))
        steps = args.steps if args.steps > 0 else 250
        return run_headless_test(scene_path, steps, policy_path, robot_hint, cmd, walk_assert=False)

    if args.headless_walk_test:
        cmd = parse_cmd_vel(args.cmd, (0.5, 0.0, 0.0))
        steps = args.steps if args.steps > 0 else 2500
        return run_headless_test(scene_path, steps, policy_path, robot_hint, cmd, walk_assert=True)

    if args.relay:
        cmd = parse_cmd_vel(args.cmd, (0.0, 0.0, 0.0))
        return run_relay_sim(
            scene_path=scene_path,
            policy_path=policy_path,
            robot_type=robot_hint,
            initial_cmd=cmd,
            relay_host=args.relay_host,
            state_port=args.state_port,
            cmd_port=args.cmd_port,
            with_gui=args.gui,
            realtime=not args.no_realtime,
            max_duration=args.duration,
        )

    if args.gui and not args.ros2:
        cmd = parse_cmd_vel(args.cmd, (0.5, 0.0, 0.0))
        return run_gui_viewer(scene_path, policy_path, robot_hint, cmd, args.demo_waypoints, args.duration)

    cmd = parse_cmd_vel(args.cmd, (0.0, 0.0, 0.0))
    return run_ros2_bridge(scene_path, policy_path, robot_hint, cmd, with_gui=args.gui)


if __name__ == "__main__":
    raise SystemExit(main())
