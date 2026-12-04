"""Synthetic 3D LiDAR and near-field RGB-D depth sensors for MuJoCo 3.8+ (G1 & Go2)."""

from typing import Optional, Union
import mujoco
import numpy as np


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


def resolve_exclude_body_id(model: mujoco.MjModel, exclude_body_name: Optional[str] = None) -> int:
    """Finds root body id to exclude from raycast hits for G1 or Go2."""
    candidates = [exclude_body_name] if exclude_body_name else ["pelvis", "base", "base_link"]
    for name in candidates:
        if name:
            bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
            if bid >= 0:
                return int(bid)
    return 1 if model.nbody > 1 else -1


def _to_rot_matrix(rot_or_yaw: Union[np.ndarray, float]) -> np.ndarray:
    arr = np.asarray(rot_or_yaw, dtype=np.float64)
    if arr.shape == (3, 3):
        return arr
    yaw = float(arr)
    cy, sy = np.cos(yaw), np.sin(yaw)
    return np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


class MujocoLidarSensor:
    """3D spinning/multi-channel LiDAR simulated via MuJoCo's C mj_multiRay with robot-tree filtering."""

    def __init__(
        self,
        model: mujoco.MjModel,
        n_rings: int = 16,
        n_azimuth: int = 120,
        v_fov_deg: tuple[float, float] = (-25.0, 15.0),
        min_range: float = 0.4,
        max_range: float = 12.0,
        noise_std: float = 0.015,
        seed: int = 42,
        exclude_body_name: Optional[str] = None,
    ) -> None:
        self.model = model
        self.min_range = min_range
        self.max_range = max_range
        self.noise_std = noise_std
        self.rng = np.random.default_rng(seed)

        v_angles = np.deg2rad(np.linspace(v_fov_deg[0], v_fov_deg[1], n_rings))
        h_angles = np.linspace(-np.pi, np.pi, n_azimuth, endpoint=False)
        vv, hh = np.meshgrid(v_angles, h_angles, indexing="ij")
        dirs = np.stack(
            [
                np.cos(vv) * np.cos(hh),
                np.cos(vv) * np.sin(hh),
                np.sin(vv),
            ],
            axis=-1,
        ).reshape(-1, 3)
        self.local_dirs = np.ascontiguousarray(dirs, dtype=np.float64)
        self.nray = int(self.local_dirs.shape[0])
        self.geomid = np.zeros(self.nray, dtype=np.int32)
        self.dist = np.zeros(self.nray, dtype=np.float64)

        self.exclude_body_id = resolve_exclude_body_id(model, exclude_body_name)
        if self.exclude_body_id >= 0:
            self.is_robot_geom = (model.body_rootid[model.geom_bodyid] == self.exclude_body_id)
        else:
            self.is_robot_geom = np.zeros(model.ngeom, dtype=bool)

    def scan(
        self,
        data: mujoco.MjData,
        sensor_pos_world: np.ndarray,
        sensor_rot_world: np.ndarray,
        world_frame: bool = True,
    ) -> np.ndarray:
        """Returns Nx3 float32 point cloud (world frame by default, or sensor frame)."""
        world_dirs = np.ascontiguousarray(self.local_dirs @ sensor_rot_world.T, dtype=np.float64)
        pnt = np.ascontiguousarray(sensor_pos_world, dtype=np.float64)

        mujoco.mj_multiRay(
            self.model,
            data,
            pnt,
            world_dirs.ravel(),
            None,
            1,
            int(self.exclude_body_id),
            self.geomid,
            self.dist,
            None,
            self.nray,
            float(self.max_range),
        )

        valid = (self.geomid >= 0) & (self.dist >= self.min_range) & (self.dist <= self.max_range)
        if np.any(valid):
            valid[valid] &= ~self.is_robot_geom[self.geomid[valid]]
        if not np.any(valid):
            return np.zeros((0, 3), dtype=np.float32)

        d_valid = self.dist[valid] + self.rng.normal(0.0, self.noise_std, size=int(np.sum(valid)))
        d_valid = np.clip(d_valid, self.min_range, self.max_range)

        if world_frame:
            pts = pnt[None, :] + world_dirs[valid] * d_valid[:, None]
        else:
            pts = self.local_dirs[valid] * d_valid[:, None]
        return pts.astype(np.float32)


class MujocoRgbdSensor:
    """Near-field downward-tilted RGB-D sensor using exact body-pose raycasting with quadratic depth noise."""

    def __init__(
        self,
        model: mujoco.MjModel,
        width: int = 80,
        height: int = 60,
        fovy_deg: float = 58.0,
        tilt_down_deg: float = 40.0,
        min_range: float = 0.35,
        max_range: float = 3.5,
        sigma_a: float = 0.004,
        sigma_b: float = 0.003,
        seed: int = 123,
        exclude_body_name: Optional[str] = None,
    ) -> None:
        self.model = model
        self.width = width
        self.height = height
        self.fovy_deg = fovy_deg
        self.tilt_down_rad = np.deg2rad(tilt_down_deg)
        self.min_range = min_range
        self.max_range = max_range
        self.sigma_a = sigma_a
        self.sigma_b = sigma_b
        self.rng = np.random.default_rng(seed)

        fy = 0.5 * height / np.tan(0.5 * np.deg2rad(fovy_deg))
        fx = fy
        cx = 0.5 * (width - 1)
        cy = 0.5 * (height - 1)
        u, v = np.meshgrid(np.arange(width), np.arange(height))
        u_norm = (u - cx) / fx
        v_norm = (v - cy) / fy

        # Optical frame (+Z forward, +X right, +Y down) unit ray directions
        dirs_cam = np.stack([u_norm, v_norm, np.ones_like(u_norm)], axis=-1)
        dirs_cam = dirs_cam / np.linalg.norm(dirs_cam, axis=-1, keepdims=True)

        ct, st = np.cos(self.tilt_down_rad), np.sin(self.tilt_down_rad)
        r_tilt = np.array([[ct, 0.0, st], [0.0, 1.0, 0.0], [-st, 0.0, ct]], dtype=np.float64)
        r_opt_to_body = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]], dtype=np.float64)
        self.r_cam_body = r_tilt @ r_opt_to_body
        self.dirs_body = np.ascontiguousarray((dirs_cam.reshape(-1, 3)) @ self.r_cam_body.T, dtype=np.float64)
        self.cos_opt_z = np.ascontiguousarray(dirs_cam.reshape(-1, 3)[:, 2], dtype=np.float64)

        self.nray = int(self.dirs_body.shape[0])
        self.geomid = np.zeros(self.nray, dtype=np.int32)
        self.dist = np.zeros(self.nray, dtype=np.float64)

        self.exclude_body_id = resolve_exclude_body_id(model, exclude_body_name)
        if self.exclude_body_id >= 0:
            self.is_robot_geom = (model.body_rootid[model.geom_bodyid] == self.exclude_body_id)
        else:
            self.is_robot_geom = np.zeros(model.ngeom, dtype=bool)

    def capture_cloud(
        self,
        data: mujoco.MjData,
        cam_pos_world: np.ndarray,
        base_rot_or_yaw: Union[np.ndarray, float],
        stride: int = 1,
    ) -> tuple[np.ndarray, Optional[np.ndarray]]:
        """Returns (Nx3 world points, depth image HxW) filtered for self-body hits."""
        del stride
        r_base = _to_rot_matrix(base_rot_or_yaw)
        dirs_w = np.ascontiguousarray(self.dirs_body @ r_base.T, dtype=np.float64)
        pnt = np.ascontiguousarray(cam_pos_world, dtype=np.float64)

        mujoco.mj_multiRay(
            self.model,
            data,
            pnt,
            dirs_w.ravel(),
            None,
            1,
            int(self.exclude_body_id),
            self.geomid,
            self.dist,
            None,
            self.nray,
            float(self.max_range),
        )

        depth_z = self.dist * self.cos_opt_z
        valid = (self.geomid >= 0) & (depth_z >= self.min_range) & (depth_z <= self.max_range)
        if np.any(valid):
            valid[valid] &= ~self.is_robot_geom[self.geomid[valid]]

        depth_img = np.where(valid, depth_z, np.nan).reshape(self.height, self.width).astype(np.float32)
        if not np.any(valid):
            return np.zeros((0, 3), dtype=np.float32), depth_img

        z_hit = depth_z[valid]
        sigma = self.sigma_a + self.sigma_b * (z_hit ** 2)
        scale_noisy = (self.dist[valid] + self.rng.normal(0.0, sigma))
        scale_noisy = np.clip(scale_noisy, self.min_range, self.max_range)
        pts_world = pnt[None, :] + dirs_w[valid] * scale_noisy[:, None]
        return pts_world.astype(np.float32), depth_img

    def close(self) -> None:
        return None
