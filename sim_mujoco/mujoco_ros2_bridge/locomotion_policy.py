"""Locomotion controllers for Unitree G1 (humanoid) and Unitree Go2 (quadruped).

Supports:
  - G1TorchPolicyController: official unitree_rl_gym 47-dim TorchScript RL policy
  - Go2TorchPolicyController: 48-dim TorchScript RL policy (Isaac joint order mapped cleanly)
  - OnnxPolicyController: optional ONNX policy wrapper
  - BuiltInPDController: fallback 500 Hz PD stance/stepping controller
"""

from pathlib import Path
from typing import Optional
import mujoco
import numpy as np


POLICIES_DIR = Path(__file__).resolve().parent.parent / "policies"

# Unitree G1 12 leg joints in unitree_rl_gym g1.yaml order
G1_LEG_JOINTS = (
    "left_hip_pitch_joint",
    "left_hip_roll_joint",
    "left_hip_yaw_joint",
    "left_knee_joint",
    "left_ankle_pitch_joint",
    "left_ankle_roll_joint",
    "right_hip_pitch_joint",
    "right_hip_roll_joint",
    "right_hip_yaw_joint",
    "right_knee_joint",
    "right_ankle_pitch_joint",
    "right_ankle_roll_joint",
)

G1_DEFAULT_LEG_ANGLES = np.array(
    [-0.1, 0.0, 0.0, 0.3, -0.2, 0.0, -0.1, 0.0, 0.0, 0.3, -0.2, 0.0],
    dtype=np.float64,
)
G1_LEG_KPS = np.array(
    [100.0, 100.0, 100.0, 150.0, 40.0, 40.0, 100.0, 100.0, 100.0, 150.0, 40.0, 40.0],
    dtype=np.float64,
)
G1_LEG_KDS = np.array(
    [2.0, 2.0, 2.0, 4.0, 2.0, 2.0, 2.0, 2.0, 2.0, 4.0, 2.0, 2.0],
    dtype=np.float64,
)

# Unitree Go2 12 joints in Isaac alphabetical order expected by go2_policy.pt
GO2_ISAAC_JOINTS = (
    "FL_hip_joint",
    "FR_hip_joint",
    "RL_hip_joint",
    "RR_hip_joint",
    "FL_thigh_joint",
    "FR_thigh_joint",
    "RL_thigh_joint",
    "RR_thigh_joint",
    "FL_calf_joint",
    "FR_calf_joint",
    "RL_calf_joint",
    "RR_calf_joint",
)


def _go2_default_angle(name: str) -> float:
    if name.endswith("_hip_joint"):
        return 0.1 if name[1] == "L" else -0.1
    if name.endswith("_thigh_joint"):
        return 0.8 if name[0] == "F" else 1.0
    if name.endswith("_calf_joint"):
        return -1.5
    raise KeyError(name)


GO2_DEFAULT_ISAAC = np.array([_go2_default_angle(n) for n in GO2_ISAAC_JOINTS], dtype=np.float64)


def detect_robot_type(model: mujoco.MjModel) -> str:
    """Detects whether loaded MuJoCo model is 'go2' or 'g1' from joint names."""
    if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "FL_hip_joint") >= 0:
        return "go2"
    return "g1"


def get_root_body_name(model: mujoco.MjModel) -> str:
    """Returns primary torso/base body name present in the MuJoCo model."""
    for cand in ("pelvis", "base", "base_link"):
        if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, cand) >= 0:
            return cand
    return mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, 1) or "world"


def _quat_to_rot(quat_wxyz: np.ndarray) -> np.ndarray:
    mat = np.zeros(9, dtype=np.float64)
    mujoco.mju_quat2Mat(mat, np.asarray(quat_wxyz, dtype=np.float64))
    return mat.reshape(3, 3)


def _clip_torques(model: mujoco.MjModel, tau: np.ndarray) -> np.ndarray:
    """Clips actuator torques only for actuators that actually enable ctrlrange."""
    limited = model.actuator_ctrllimited.astype(bool)
    if not np.any(limited):
        return tau
    out = tau.copy()
    out[limited] = np.clip(
        out[limited],
        model.actuator_ctrlrange[limited, 0],
        model.actuator_ctrlrange[limited, 1],
    )
    return out


def _map_joints_and_actuators(model: mujoco.MjModel, ordered_joint_names: tuple[str, ...]):
    """Builds exact (qpos_idx, qvel_idx, actuator_idx) arrays for ordered joint names."""
    joint_to_act = {}
    for act_idx in range(model.nu):
        jnt_id = int(model.actuator_trnid[act_idx, 0])
        if jnt_id >= 0:
            joint_to_act[jnt_id] = act_idx

    qpos_idx = []
    qvel_idx = []
    act_idx = []
    for name in ordered_joint_names:
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if jid < 0:
            raise ValueError(f"Required joint '{name}' not found in MuJoCo model")
        if jid not in joint_to_act:
            raise ValueError(f"No actuator bound to joint '{name}'")
        qpos_idx.append(int(model.jnt_qposadr[jid]))
        qvel_idx.append(int(model.jnt_dofadr[jid]))
        act_idx.append(int(joint_to_act[jid]))

    # Extra actuators (e.g., waist/arms on g1_23dof) held at neutral PD
    used = set(act_idx)
    extra_act = []
    extra_qpos = []
    extra_qvel = []
    for a_i in range(model.nu):
        if a_i in used:
            continue
        jid = int(model.actuator_trnid[a_i, 0])
        if jid >= 0:
            extra_act.append(a_i)
            extra_qpos.append(int(model.jnt_qposadr[jid]))
            extra_qvel.append(int(model.jnt_dofadr[jid]))

    return (
        np.asarray(qpos_idx, dtype=np.int32),
        np.asarray(qvel_idx, dtype=np.int32),
        np.asarray(act_idx, dtype=np.int32),
        np.asarray(extra_qpos, dtype=np.int32),
        np.asarray(extra_qvel, dtype=np.int32),
        np.asarray(extra_act, dtype=np.int32),
    )


class G1TorchPolicyController:
    """unitree_rl_gym 47-dim TorchScript RL controller for Unitree G1."""

    def __init__(self, model: mujoco.MjModel, policy_path: Path) -> None:
        import torch

        self.torch = torch
        self.model = model
        self.robot_type = "g1"
        self.policy = torch.jit.load(str(policy_path), map_location="cpu")
        self.policy.eval()

        (
            self.qpos_idx,
            self.qvel_idx,
            self.act_idx,
            self.extra_qpos,
            self.extra_qvel,
            self.extra_act,
        ) = _map_joints_and_actuators(model, G1_LEG_JOINTS)

        self.default_angles = G1_DEFAULT_LEG_ANGLES.copy()
        self.kps = G1_LEG_KPS.copy()
        self.kds = G1_LEG_KDS.copy()
        self.ang_vel_scale = 0.25
        self.dof_pos_scale = 1.0
        self.dof_vel_scale = 0.05
        self.action_scale = 0.25
        self.cmd_scale = np.array([2.0, 2.0, 0.25], dtype=np.float32)
        self.period = 0.8
        self.decimation = 10

        self.step_counter = 0
        self.last_action = np.zeros(12, dtype=np.float32)
        self.target_dof_pos = self.default_angles.copy()

    def reset(self, data: mujoco.MjData) -> None:
        data.qpos[0:3] = [0.0, 0.0, 0.793]
        data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
        data.qpos[self.qpos_idx] = self.default_angles
        if len(self.extra_qpos) > 0:
            data.qpos[self.extra_qpos] = 0.0
        data.qvel[:] = 0.0
        self.step_counter = 0
        self.last_action.fill(0.0)
        self.target_dof_pos = self.default_angles.copy()

    def compute_torques(
        self,
        data: mujoco.MjData,
        cmd_vel: tuple[float, float, float],
        swing_height: float = 0.08,
        dt: float = 0.002,
    ) -> np.ndarray:
        del swing_height
        qj = data.qpos[self.qpos_idx]
        dqj = data.qvel[self.qvel_idx]

        if self.step_counter % self.decimation == 0:
            qw, qx, qy, qz = data.qpos[3:7]
            grav_body = np.array(
                [
                    2.0 * (-qz * qx + qw * qy),
                    -2.0 * (qz * qy + qw * qx),
                    1.0 - 2.0 * (qw * qw + qz * qz),
                ],
                dtype=np.float32,
            )
            omega = data.qvel[3:6].astype(np.float32) * self.ang_vel_scale
            cmd = np.asarray(cmd_vel, dtype=np.float32) * self.cmd_scale
            phase = ((self.step_counter * dt) % self.period) / self.period
            sin_p = np.float32(np.sin(2.0 * np.pi * phase))
            cos_p = np.float32(np.cos(2.0 * np.pi * phase))

            obs = np.concatenate(
                [
                    omega,
                    grav_body,
                    cmd,
                    ((qj - self.default_angles) * self.dof_pos_scale).astype(np.float32),
                    (dqj * self.dof_vel_scale).astype(np.float32),
                    self.last_action,
                    np.array([sin_p, cos_p], dtype=np.float32),
                ]
            ).astype(np.float32)

            with self.torch.no_grad():
                act = self.policy(self.torch.from_numpy(obs).unsqueeze(0)).cpu().numpy().squeeze()
            self.last_action = act[:12].astype(np.float32)
            self.target_dof_pos = self.last_action.astype(np.float64) * self.action_scale + self.default_angles

        tau_full = np.zeros(self.model.nu, dtype=np.float64)
        tau_full[self.act_idx] = self.kps * (self.target_dof_pos - qj) - self.kds * dqj
        if len(self.extra_act) > 0:
            tau_full[self.extra_act] = -60.0 * data.qpos[self.extra_qpos] - 2.0 * data.qvel[self.extra_qvel]
        self.step_counter += 1
        return _clip_torques(self.model, tau_full)


class Go2TorchPolicyController:
    """48-dim TorchScript RL controller for Unitree Go2 (FERBIN12 / Isaac Lab convention)."""

    def __init__(self, model: mujoco.MjModel, policy_path: Path, body_ang_from_world: bool = False) -> None:
        import torch

        self.torch = torch
        self.model = model
        self.robot_type = "go2"
        self.body_ang_from_world = body_ang_from_world
        self.policy = self._load_torch_policy(policy_path)
        self.policy.eval()

        self.qpos_idx, self.qvel_idx, self.act_idx, _, _, _ = _map_joints_and_actuators(model, GO2_ISAAC_JOINTS)

        self.default_isaac = GO2_DEFAULT_ISAAC.copy()
        self.kp = 25.0
        self.kd = 0.5
        self.action_scale = 0.25
        self.decimation = 10

        self.step_counter = 0
        self.last_action = np.zeros(12, dtype=np.float32)
        self.target_isaac = self.default_isaac.copy()

    def _load_torch_policy(self, policy_path: Path):
        torch = self.torch
        try:
            return torch.jit.load(str(policy_path), map_location="cpu")
        except Exception:
            ckpt = torch.load(str(policy_path), map_location="cpu", weights_only=False)
            if isinstance(ckpt, torch.nn.Module):
                return ckpt
            sd = ckpt.get("actor_state_dict") or ckpt.get("model_state_dict") or ckpt
            layers = []
            weight_keys = sorted(
                [k for k in sd if k.endswith(".weight") and ("actor" in k or "mlp" in k)],
                key=lambda s: int("".join(ch for ch in s.split(".")[-2] if ch.isdigit()) or 0),
            )
            for idx, wk in enumerate(weight_keys):
                w = sd[wk]
                b = sd[wk[:-7] + ".bias"]
                lin = torch.nn.Linear(w.shape[1], w.shape[0])
                lin.weight.data.copy_(w)
                lin.bias.data.copy_(b)
                layers.append(lin)
                if idx < len(weight_keys) - 1:
                    layers.append(torch.nn.ELU())
            return torch.nn.Sequential(*layers)

    def reset(self, data: mujoco.MjData) -> None:
        data.qpos[0:3] = [0.0, 0.0, 0.42]
        data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
        data.qpos[self.qpos_idx] = self.default_isaac
        data.qvel[:] = 0.0
        self.step_counter = 0
        self.last_action.fill(0.0)
        self.target_isaac = self.default_isaac.copy()

    def compute_torques(
        self,
        data: mujoco.MjData,
        cmd_vel: tuple[float, float, float],
        swing_height: float = 0.08,
        dt: float = 0.002,
    ) -> np.ndarray:
        del swing_height, dt
        qj = data.qpos[self.qpos_idx]
        dqj = data.qvel[self.qvel_idx]

        if self.step_counter % self.decimation == 0:
            rot = _quat_to_rot(data.qpos[3:7])
            lin_b = (rot.T @ data.qvel[0:3]).astype(np.float32)
            ang_raw = data.qvel[3:6]
            ang_b = (rot.T @ ang_raw if self.body_ang_from_world else ang_raw).astype(np.float32)
            grav_b = (rot.T @ np.array([0.0, 0.0, -1.0])).astype(np.float32)
            cmd = np.asarray(cmd_vel, dtype=np.float32)

            obs = np.concatenate(
                [
                    lin_b,
                    ang_b,
                    grav_b,
                    cmd,
                    (qj - self.default_isaac).astype(np.float32),
                    dqj.astype(np.float32),
                    self.last_action,
                ]
            ).astype(np.float32)

            with self.torch.no_grad():
                act = self.policy(self.torch.from_numpy(obs).unsqueeze(0)).cpu().numpy().squeeze()
            self.last_action = act[:12].astype(np.float32)
            self.target_isaac = self.default_isaac + self.action_scale * self.last_action.astype(np.float64)

        tau_full = np.zeros(self.model.nu, dtype=np.float64)
        tau_full[self.act_idx] = self.kp * (self.target_isaac - qj) - self.kd * dqj
        self.step_counter += 1
        return _clip_torques(self.model, tau_full)


class BuiltInPDController:
    """Fallback 500 Hz PD stance stabilizer for G1 or Go2 when RL weights/PyTorch are absent."""

    def __init__(self, model: mujoco.MjModel, robot_type: Optional[str] = None) -> None:
        self.model = model
        self.robot_type = robot_type or detect_robot_type(model)
        if self.robot_type == "go2":
            self.qpos_idx, self.qvel_idx, self.act_idx, _, _, _ = _map_joints_and_actuators(model, GO2_ISAAC_JOINTS)
            self.default_q = GO2_DEFAULT_ISAAC.copy()
            self.kp = np.full(12, 25.0, dtype=np.float64)
            self.kd = np.full(12, 0.8, dtype=np.float64)
            self.spawn_z = 0.42
        else:
            self.qpos_idx, self.qvel_idx, self.act_idx, self.extra_qpos, self.extra_qvel, self.extra_act = (
                _map_joints_and_actuators(model, G1_LEG_JOINTS)
            )
            self.default_q = G1_DEFAULT_LEG_ANGLES.copy()
            self.kp = G1_LEG_KPS.copy()
            self.kd = G1_LEG_KDS.copy()
            self.spawn_z = 0.793
        self.phase = 0.0

    def reset(self, data: mujoco.MjData) -> None:
        data.qpos[0:3] = [0.0, 0.0, self.spawn_z]
        data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
        data.qpos[self.qpos_idx] = self.default_q
        data.qvel[:] = 0.0
        self.phase = 0.0

    def compute_torques(
        self,
        data: mujoco.MjData,
        cmd_vel: tuple[float, float, float],
        swing_height: float = 0.08,
        dt: float = 0.002,
    ) -> np.ndarray:
        del cmd_vel, swing_height, dt
        q = data.qpos[self.qpos_idx]
        dq = data.qvel[self.qvel_idx]
        tau_full = np.zeros(self.model.nu, dtype=np.float64)
        tau_full[self.act_idx] = self.kp * (self.default_q - q) - self.kd * dq
        if self.robot_type == "g1" and len(getattr(self, "extra_act", [])) > 0:
            tau_full[self.extra_act] = -60.0 * data.qpos[self.extra_qpos] - 2.0 * data.qvel[self.extra_qvel]
        return _clip_torques(self.model, tau_full)


# Backward-compatible alias
BuiltInG1PDController = BuiltInPDController


class OnnxPolicyController:
    """Optional ONNX RL locomotion controller wrapper (unitree_rl_gym / Go2 convention)."""

    def __init__(self, model: mujoco.MjModel, policy_path: Path, robot_type: Optional[str] = None) -> None:
        import onnxruntime as ort

        self.model = model
        self.robot_type = robot_type or detect_robot_type(model)
        self.session = ort.InferenceSession(str(policy_path), providers=["CPUExecutionProvider"])
        self.input_name = self.session.get_inputs()[0].name
        self.fallback_pd = BuiltInPDController(model, self.robot_type)
        self.last_action = np.zeros(12, dtype=np.float32)

        if self.robot_type == "go2":
            self.qpos_idx, self.qvel_idx, self.act_idx, _, _, _ = _map_joints_and_actuators(model, GO2_ISAAC_JOINTS)
            self.default_q = GO2_DEFAULT_ISAAC.copy()
            self.kp = np.full(12, 25.0, dtype=np.float64)
            self.kd = np.full(12, 0.5, dtype=np.float64)
        else:
            self.qpos_idx, self.qvel_idx, self.act_idx, _, _, _ = _map_joints_and_actuators(model, G1_LEG_JOINTS)
            self.default_q = G1_DEFAULT_LEG_ANGLES.copy()
            self.kp = G1_LEG_KPS.copy()
            self.kd = G1_LEG_KDS.copy()
        self.step_counter = 0
        self.target_q = self.default_q.copy()

    def reset(self, data: mujoco.MjData) -> None:
        self.fallback_pd.reset(data)
        self.last_action.fill(0.0)
        self.step_counter = 0
        self.target_q = self.default_q.copy()

    def compute_torques(
        self,
        data: mujoco.MjData,
        cmd_vel: tuple[float, float, float],
        swing_height: float = 0.08,
        dt: float = 0.002,
    ) -> np.ndarray:
        qj = data.qpos[self.qpos_idx]
        dqj = data.qvel[self.qvel_idx]
        if self.step_counter % 10 == 0:
            rot = _quat_to_rot(data.qpos[3:7])
            if self.robot_type == "go2":
                obs = np.concatenate(
                    [
                        (rot.T @ data.qvel[0:3]).astype(np.float32),
                        data.qvel[3:6].astype(np.float32),
                        (rot.T @ np.array([0.0, 0.0, -1.0])).astype(np.float32),
                        np.asarray(cmd_vel, dtype=np.float32),
                        (qj - self.default_q).astype(np.float32),
                        dqj.astype(np.float32),
                        self.last_action,
                    ]
                )[None, :]
            else:
                phase = ((self.step_counter * dt) % 0.8) / 0.8
                obs = np.concatenate(
                    [
                        (data.qvel[3:6] * 0.25).astype(np.float32),
                        (rot.T @ np.array([0.0, 0.0, -1.0])).astype(np.float32),
                        (np.asarray(cmd_vel, dtype=np.float32) * np.array([2.0, 2.0, 0.25], dtype=np.float32)),
                        (qj - self.default_q).astype(np.float32),
                        (dqj * 0.05).astype(np.float32),
                        self.last_action,
                        np.array([np.sin(2.0 * np.pi * phase), np.cos(2.0 * np.pi * phase)], dtype=np.float32),
                    ]
                )[None, :]
            expected_dim = self.session.get_inputs()[0].shape[-1]
            if isinstance(expected_dim, int) and expected_dim != obs.shape[1]:
                return self.fallback_pd.compute_torques(data, cmd_vel, swing_height, dt)
            act = self.session.run(None, {self.input_name: obs})[0][0]
            self.last_action = act[:12].astype(np.float32)
            self.target_q = self.default_q + 0.25 * self.last_action.astype(np.float64)

        tau_full = np.zeros(self.model.nu, dtype=np.float64)
        tau_full[self.act_idx] = self.kp * (self.target_q - qj) - self.kd * dqj
        self.step_counter += 1
        return _clip_torques(self.model, tau_full)


def resolve_default_policy(robot_type: str) -> Optional[Path]:
    """Finds the default downloaded TorchScript or ONNX policy for a given robot."""
    candidates = (
        [POLICIES_DIR / "go2" / "go2_policy.pt", POLICIES_DIR / "go2" / "go2_policy.onnx"]
        if robot_type == "go2"
        else [POLICIES_DIR / "g1" / "motion.pt", POLICIES_DIR / "g1_policy.onnx"]
    )
    for c in candidates:
        if c.exists():
            return c
    return None


def create_locomotion_controller(
    model: mujoco.MjModel,
    policy_path: Optional[Path] = None,
    robot_type: Optional[str] = None,
):
    rtype = robot_type or detect_robot_type(model)
    resolved = policy_path if (policy_path is not None and str(policy_path) != "") else resolve_default_policy(rtype)

    if resolved is not None and resolved.exists():
        try:
            if resolved.suffix == ".pt":
                return (
                    Go2TorchPolicyController(model, resolved)
                    if rtype == "go2"
                    else G1TorchPolicyController(model, resolved)
                )
            if resolved.suffix == ".onnx":
                return OnnxPolicyController(model, resolved, robot_type=rtype)
        except Exception as exc:
            print(f"[locomotion_policy] Falling back to BuiltInPDController ({exc})")
    return BuiltInPDController(model, robot_type=rtype)


def extract_foot_contacts(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    robot_type: Optional[str] = None,
) -> dict:
    """Extracts ground-contact flags and averaged stance-foot XYZ coordinate for G1 or Go2."""
    rtype = robot_type or detect_robot_type(model)
    if rtype == "go2":
        feet = {}
        sole_positions = {}
        grounded_pts = []
        for fname in ("FL", "FR", "RL", "RR"):
            gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, fname)
            bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"{fname}_foot")
            in_contact = False
            for c_idx in range(data.ncon):
                con = data.contact[c_idx]
                if gid >= 0 and (con.geom1 == gid or con.geom2 == gid):
                    in_contact = True
                    break
                if bid >= 0 and (model.geom_bodyid[con.geom1] == bid or model.geom_bodyid[con.geom2] == bid):
                    in_contact = True
                    break
            pos = (
                data.geom_xpos[gid].copy() - np.array([0.0, 0.0, 0.02])
                if gid >= 0
                else (data.xpos[bid].copy() if bid >= 0 else np.zeros(3))
            )
            feet[fname] = in_contact
            sole_positions[fname] = pos
            if in_contact:
                grounded_pts.append(pos)
        stance_pt = np.mean(grounded_pts, axis=0) if grounded_pts else None
        return {
            "robot": "go2",
            "feet": feet,
            "sole_positions": sole_positions,
            "num_contacts": len(grounded_pts),
            "stance_point": stance_pt,
        }

    left_body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "left_ankle_roll_link")
    right_body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "right_ankle_roll_link")
    left_contact = False
    right_contact = False
    for c_idx in range(data.ncon):
        con = data.contact[c_idx]
        b1 = model.geom_bodyid[con.geom1]
        b2 = model.geom_bodyid[con.geom2]
        if b1 == left_body or b2 == left_body:
            left_contact = True
        if b1 == right_body or b2 == right_body:
            right_contact = True
    left_pos = data.xpos[left_body].copy() - np.array([0.0, 0.0, 0.03])
    right_pos = data.xpos[right_body].copy() - np.array([0.0, 0.0, 0.03])
    grounded = []
    if left_contact:
        grounded.append(left_pos)
    if right_contact:
        grounded.append(right_pos)
    stance_pt = np.mean(grounded, axis=0) if grounded else None
    return {
        "robot": "g1",
        "left_contact": left_contact,
        "right_contact": right_contact,
        "left_sole_pos": left_pos,
        "right_sole_pos": right_pos,
        "num_contacts": len(grounded),
        "stance_point": stance_pt,
    }
