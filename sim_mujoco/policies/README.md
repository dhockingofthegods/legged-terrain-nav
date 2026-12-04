# Pretrained RL Locomotion Policies

This directory stores lightweight TorchScript RL locomotion policies downloaded for closed-loop MuJoCo simulation of **Unitree G1 (Humanoid)** and **Unitree Go2 (Quadruped)**:

## 1. Unitree G1 (`g1/motion.pt`)
- **Source**: [`unitreerobotics/unitree_rl_gym`](https://github.com/unitreerobotics/unitree_rl_gym/blob/main/deploy/pre_train/g1/motion.pt) (BSD-3-Clause)
- **Format**: PyTorch TorchScript (`~146 KB`)
- **Matching Robot MJCF**: `sim_mujoco/models/robots/g1_12dof.xml` (12 actuated leg DOFs, paired with local STL meshes in `$UNITREE_MUJOCO_DIR/unitree_robots/g1/meshes`)
- **Observation (`47`-dim float32 @ 50 Hz)**:
  - `omega * 0.25` (3, body angular velocity)
  - `gravity_orientation` (3, projected gravity in body frame)
  - `cmd * [2.0, 2.0, 0.25]` (3, velocity command `(vx, vy, wz)`)
  - `(qj - default_angles) * 1.0` (12)
  - `dqj * 0.05` (12)
  - `prev_action` (12)
  - `[sin(2*pi*phase), cos(2*pi*phase)]` (2, `period = 0.8 s`)
- **Action (`12`-dim)**: `target_dof_pos = action * 0.25 + default_angles`, tracked at 500 Hz via joint PD (`kps=[100,100,100,150,40,40]*2`, `kds=[2,2,2,4,2,2]*2`).

## 2. Unitree Go2 (`go2/go2_policy.pt`)
- **Source**: [`FERBIN12/go2-quadruped-locomotion-mujoco`](https://github.com/FERBIN12/go2-quadruped-locomotion-mujoco/blob/main/policy/go2_policy.pt) (MIT)
- **Format**: PyTorch TorchScript (`~777 KB`)
- **Matching Robot MJCF**: `$MUJOCO_MENAGERIE_DIR/unitree_go2/go2.xml` (12 actuated leg DOFs in `FL/FR/RL/RR` order, mapped cleanly to Isaac alphabetical joint order inside `Go2TorchPolicyController`)
- **Observation (`48`-dim float32 @ 50 Hz)**:
  - `lin_vel_body` (3)
  - `ang_vel_body` (3)
  - `gravity_body` (3)
  - `cmd` (3, `(vx, vy, wz)`)
  - `(q_isaac - default_isaac)` (12)
  - `dq_isaac` (12)
  - `prev_action_isaac` (12)
- **Action (`12`-dim in Isaac order)**: `target_isaac = default_isaac + 0.25 * action`, tracked at 500 Hz via joint PD (`kp=25.0`, `kd=0.5`).

## Fallback Controller
When no policy file is found (or PyTorch/ONNX runtime is absent), `locomotion_policy.py` falls back to `BuiltInPDController`.
