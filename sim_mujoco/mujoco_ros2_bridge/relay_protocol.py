"""Binary TCP/UDP protocol for Host MuJoCo <-> Docker ROS 2 zero-dependency relay."""

from __future__ import annotations

import json
import socket
import struct
from typing import Optional
import numpy as np


DEFAULT_HOST = "127.0.0.1"
DEFAULT_STATE_PORT = 9870
DEFAULT_CMD_PORT = 9871

MSG_HELLO = 1
MSG_STATE = 2
MSG_LIDAR = 3
MSG_RGBD = 4

_FRAME_HDR = struct.Struct("!BI")
_STATE_HDR = struct.Struct("!17dB3dH")
_CLOUD_HDR = struct.Struct("!d")
_CMD_UDP = struct.Struct("!4d")


def _recv_exact(sock: socket.socket, nbytes: int) -> Optional[bytes]:
    buf = bytearray()
    while len(buf) < nbytes:
        chunk = sock.recv(nbytes - len(buf))
        if not chunk:
            return None
        buf.extend(chunk)
    return bytes(buf)


def send_frame(sock: socket.socket, msg_type: int, payload: bytes) -> None:
    sock.sendall(_FRAME_HDR.pack(msg_type, len(payload)) + payload)


def recv_frame(sock: socket.socket) -> Optional[tuple[int, bytes]]:
    hdr = _recv_exact(sock, _FRAME_HDR.size)
    if hdr is None:
        return None
    msg_type, length = _FRAME_HDR.unpack(hdr)
    if length == 0:
        return msg_type, b""
    payload = _recv_exact(sock, length)
    if payload is None:
        return None
    return msg_type, payload


def pack_hello(robot_type: str, joint_names: list[str]) -> bytes:
    return json.dumps({"robot_type": robot_type, "joint_names": list(joint_names)}).encode("utf-8")


def unpack_hello(payload: bytes) -> dict:
    return json.loads(payload.decode("utf-8"))


def pack_state(
    sim_time: float,
    pos_xyz,
    quat_wxyz,
    lin_vel_w,
    ang_vel_b,
    lin_acc_w,
    stance_point,
    joint_pos,
    joint_vel,
) -> bytes:
    has_stance = 1 if stance_point is not None else 0
    sp = stance_point if has_stance else (0.0, 0.0, 0.0)
    jp = np.asarray(joint_pos, dtype=np.float64)
    jv = np.asarray(joint_vel, dtype=np.float64)
    n_j = int(jp.shape[0])
    hdr = _STATE_HDR.pack(
        float(sim_time),
        float(pos_xyz[0]), float(pos_xyz[1]), float(pos_xyz[2]),
        float(quat_wxyz[0]), float(quat_wxyz[1]), float(quat_wxyz[2]), float(quat_wxyz[3]),
        float(lin_vel_w[0]), float(lin_vel_w[1]), float(lin_vel_w[2]),
        float(ang_vel_b[0]), float(ang_vel_b[1]), float(ang_vel_b[2]),
        float(lin_acc_w[0]), float(lin_acc_w[1]), float(lin_acc_w[2]),
        has_stance,
        float(sp[0]), float(sp[1]), float(sp[2]),
        n_j,
    )
    return hdr + jp.tobytes() + jv.tobytes()


def unpack_state(payload: bytes) -> dict:
    vals = _STATE_HDR.unpack_from(payload, 0)
    offset = _STATE_HDR.size
    n_j = int(vals[21])
    arr = np.frombuffer(payload, dtype=np.float64, count=2 * n_j, offset=offset)
    return {
        "sim_time": vals[0],
        "pos": np.array(vals[1:4], dtype=np.float64),
        "quat": np.array(vals[4:8], dtype=np.float64),
        "lin_vel_w": np.array(vals[8:11], dtype=np.float64),
        "ang_vel_b": np.array(vals[11:14], dtype=np.float64),
        "lin_acc_w": np.array(vals[14:17], dtype=np.float64),
        "has_stance": bool(vals[17]),
        "stance_xyz": np.array(vals[18:21], dtype=np.float64),
        "joint_pos": arr[:n_j].copy(),
        "joint_vel": arr[n_j:].copy(),
    }


def pack_cloud(sim_time: float, pts_xyz: np.ndarray) -> bytes:
    pts = np.ascontiguousarray(pts_xyz, dtype=np.float32)
    return _CLOUD_HDR.pack(float(sim_time)) + pts.tobytes()


def unpack_cloud(payload: bytes) -> tuple[float, np.ndarray]:
    (sim_time,) = _CLOUD_HDR.unpack_from(payload, 0)
    raw = payload[_CLOUD_HDR.size :]
    if not raw:
        return float(sim_time), np.zeros((0, 3), dtype=np.float32)
    pts = np.frombuffer(raw, dtype=np.float32).reshape(-1, 3).copy()
    return float(sim_time), pts


def pack_cmd_udp(vx: float, vy: float, wz: float, swing_height: float) -> bytes:
    return _CMD_UDP.pack(float(vx), float(vy), float(wz), float(swing_height))


def unpack_cmd_udp(packet: bytes) -> tuple[float, float, float, float]:
    return _CMD_UDP.unpack(packet[: _CMD_UDP.size])
