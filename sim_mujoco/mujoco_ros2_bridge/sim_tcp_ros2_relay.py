#!/usr/bin/env python3
"""Pure ROS 2 Humble TCP/UDP relay bridging Host MuJoCo <-> Docker ROS 2 Nav2 stack."""

from __future__ import annotations

import argparse
import socket
import sys
import threading
from typing import Optional
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
import tf2_ros
from geometry_msgs.msg import PointStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState, PointCloud2
from terrain_nav_msgs.msg import TerrainHints

try:
    from .mujoco_g1_bridge import (
        build_imu_msg,
        build_joint_state_msg,
        build_odom_tf_msg,
        build_static_sensor_tf_msgs,
        make_pointcloud2,
        quat_to_rot_matrix,
    )
    from .relay_protocol import (
        DEFAULT_CMD_PORT,
        DEFAULT_HOST,
        DEFAULT_STATE_PORT,
        MSG_HELLO,
        MSG_LIDAR,
        MSG_RGBD,
        MSG_STATE,
        pack_cmd_udp,
        recv_frame,
        unpack_cloud,
        unpack_hello,
        unpack_state,
    )
except ImportError:
    from mujoco_g1_bridge import (
        build_imu_msg,
        build_joint_state_msg,
        build_odom_tf_msg,
        build_static_sensor_tf_msgs,
        make_pointcloud2,
        quat_to_rot_matrix,
    )
    from relay_protocol import (
        DEFAULT_CMD_PORT,
        DEFAULT_HOST,
        DEFAULT_STATE_PORT,
        MSG_HELLO,
        MSG_LIDAR,
        MSG_RGBD,
        MSG_STATE,
        pack_cmd_udp,
        recv_frame,
        unpack_cloud,
        unpack_hello,
        unpack_state,
    )


class SimTcpRos2RelayNode(Node):
    """Receives MuJoCo state/clouds over TCP and publishes ROS 2 TF/Odom/PointCloud2 + forwards /cmd_vel_safe via UDP."""

    def __init__(self, state_port: int, cmd_host: str, cmd_port: int, robot_default: str) -> None:
        super().__init__("sim_tcp_ros2_relay")
        self.state_port = state_port
        self.cmd_target = (cmd_host, cmd_port)
        self.robot_type = robot_default
        self.joint_names: list[str] = []

        reliable_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.odom_pub = self.create_publisher(Odometry, "/odometry/high_rate", reliable_qos)
        self.imu_pub = self.create_publisher(Imu, "/imu/data", reliable_qos)
        self.joint_pub = self.create_publisher(JointState, "/joint_states", reliable_qos)
        self.lidar_pub = self.create_publisher(PointCloud2, "/lidar/points", reliable_qos)
        self.rgbd_pub = self.create_publisher(PointCloud2, "/rgbd/points", reliable_qos)
        self.stance_pub = self.create_publisher(PointStamped, "/foot_contacts/stance_point", reliable_qos)

        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        self.static_tf_broadcaster = tf2_ros.StaticTransformBroadcaster(self)
        self.static_tf_broadcaster.sendTransform(
            build_static_sensor_tf_msgs(self.robot_type, self.get_clock().now().to_msg())
        )

        self.cmd_lock = threading.Lock()
        self.cmd_vel = (0.0, 0.0, 0.0)
        self.swing_height = 0.08
        self.udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        self.create_subscription(Twist, "/cmd_vel_safe", self._on_cmd_safe, 10)
        self.create_subscription(TerrainHints, "/navigation/terrain_hints", self._on_hints, 10)
        self.create_timer(0.05, self._send_cmd_udp)  # 20 Hz heartbeat keeps sim watchdog alive

        self._stop_event = threading.Event()
        self._tcp_thread = threading.Thread(target=self._tcp_server_loop, daemon=True)
        self._tcp_thread.start()
        self.get_logger().info(
            f"sim_tcp_ros2_relay listening on TCP 0.0.0.0:{state_port}, UDP cmds -> {cmd_host}:{cmd_port}"
        )

    def _on_cmd_safe(self, msg: Twist) -> None:
        with self.cmd_lock:
            self.cmd_vel = (float(msg.linear.x), float(msg.linear.y), float(msg.angular.z))
        self._send_cmd_udp()

    def _on_hints(self, msg: TerrainHints) -> None:
        with self.cmd_lock:
            self.swing_height = float(msg.recommended_swing_height)
        self._send_cmd_udp()

    def _send_cmd_udp(self) -> None:
        with self.cmd_lock:
            pkt = pack_cmd_udp(self.cmd_vel[0], self.cmd_vel[1], self.cmd_vel[2], self.swing_height)
        try:
            self.udp_sock.sendto(pkt, self.cmd_target)
        except OSError:
            pass

    def _tcp_server_loop(self) -> None:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("0.0.0.0", self.state_port))
        srv.listen(2)
        srv.settimeout(0.5)

        try:
            while not self._stop_event.is_set() and rclpy.ok():
                try:
                    conn, addr = srv.accept()
                except socket.timeout:
                    continue
                self.get_logger().info(f"Connected to MuJoCo host at {addr}")
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                conn.settimeout(2.0)
                with conn:
                    while not self._stop_event.is_set() and rclpy.ok():
                        try:
                            frame = recv_frame(conn)
                        except socket.timeout:
                            continue
                        except OSError:
                            break
                        if frame is None:
                            break
                        self._handle_frame(*frame)
                self.get_logger().info("MuJoCo host disconnected; waiting for reconnect...")
        finally:
            srv.close()

    def _handle_frame(self, msg_type: int, payload: bytes) -> None:
        stamp = self.get_clock().now().to_msg()
        if msg_type == MSG_HELLO:
            meta = unpack_hello(payload)
            self.robot_type = str(meta.get("robot_type", self.robot_type))
            self.joint_names = list(meta.get("joint_names", []))
            self.static_tf_broadcaster.sendTransform(build_static_sensor_tf_msgs(self.robot_type, stamp))
            self.get_logger().info(
                f"Configured relay for robot={self.robot_type} ({len(self.joint_names)} joints)"
            )
            return

        if msg_type == MSG_STATE:
            st = unpack_state(payload)
            pos = st["pos"]
            quat = st["quat"]
            rot = quat_to_rot_matrix(quat)
            lin_vel_b = rot.T @ st["lin_vel_w"]
            ang_vel_b = st["ang_vel_b"]

            self.tf_broadcaster.sendTransform(build_odom_tf_msg(pos, quat, stamp))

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

            self.imu_pub.publish(build_imu_msg(quat, ang_vel_b, st["lin_acc_w"], stamp))
            if self.joint_names and len(self.joint_names) == len(st["joint_pos"]):
                self.joint_pub.publish(
                    build_joint_state_msg(self.joint_names, st["joint_pos"], st["joint_vel"], stamp)
                )

            if st["has_stance"]:
                sp = PointStamped()
                sp.header.stamp = stamp
                sp.header.frame_id = "odom"
                sp.point.x = float(st["stance_xyz"][0])
                sp.point.y = float(st["stance_xyz"][1])
                sp.point.z = float(st["stance_xyz"][2])
                self.stance_pub.publish(sp)
            return

        if msg_type == MSG_LIDAR:
            _, pts = unpack_cloud(payload)
            self.lidar_pub.publish(make_pointcloud2(pts, "lidar_link", stamp))
            return

        if msg_type == MSG_RGBD:
            _, pts = unpack_cloud(payload)
            self.rgbd_pub.publish(make_pointcloud2(pts, "base_link", stamp))

    def shutdown(self) -> None:
        self._stop_event.set()
        if self._tcp_thread.is_alive():
            self._tcp_thread.join(timeout=1.0)
        self.udp_sock.close()


def main() -> int:
    parser = argparse.ArgumentParser(description="TCP/UDP relay node bridging MuJoCo host into ROS 2")
    parser.add_argument("--state-port", type=int, default=DEFAULT_STATE_PORT)
    parser.add_argument("--cmd-host", default=DEFAULT_HOST)
    parser.add_argument("--cmd-port", type=int, default=DEFAULT_CMD_PORT)
    parser.add_argument("--robot", choices=["g1", "go2"], default="g1")
    args, unknown = parser.parse_known_args()

    rclpy.init(args=unknown)
    node = SimTcpRos2RelayNode(args.state_port, args.cmd_host, args.cmd_port, args.robot)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
