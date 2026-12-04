#!/usr/bin/env bash
set -euo pipefail

if [[ $# -lt 2 ]]; then
  echo "Usage: $0 <x> <y> [yaw_rad=0.0] [timeout_sec=35.0] [container_name=legged_nav_ros2]"
  exit 1
fi

GOAL_X="$1"
GOAL_Y="$2"
GOAL_YAW="${3:-0.0}"
TIMEOUT_SEC="${4:-35.0}"
CONTAINER_NAME="${5:-legged_nav_ros2}"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

if [[ -n "${ROS2_DOCKER_IMAGE:-}" ]]; then
  IMAGE="${ROS2_DOCKER_IMAGE}"
elif docker image inspect legged-terrain-nav:humble >/dev/null 2>&1; then
  IMAGE="legged-terrain-nav:humble"
elif docker image inspect g1nav_nav2:latest >/dev/null 2>&1; then
  IMAGE="g1nav_nav2:latest"
else
  IMAGE="legged-terrain-nav:humble"
fi

PY_CMD=$(cat << 'EOF'
import math, sys, time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose

gx, gy, gyaw, timeout_s = float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])

class GoalSender(Node):
    def __init__(self):
        super().__init__('nav_goal_sender')
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.last_fb = 0.0

    def run(self):
        if not self.client.wait_for_server(timeout_sec=15.0):
            print('[goal] ERROR: navigate_to_pose action server not available')
            return 2

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'odom'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = gx
        goal.pose.pose.position.y = gy
        goal.pose.pose.orientation.z = math.sin(0.5 * gyaw)
        goal.pose.pose.orientation.w = math.cos(0.5 * gyaw)

        def on_fb(fb_msg):
            now = time.time()
            if now - self.last_fb >= 1.0:
                self.last_fb = now
                fb = fb_msg.feedback
                p = fb.current_pose.pose.position
                print(f"[goal] pos=({p.x:+.2f},{p.y:+.2f}) dist_rem={fb.distance_remaining:.2f}m recoveries={fb.number_of_recoveries}", flush=True)

        print(f"[goal] Sending NavigateToPose -> ({gx:+.2f}, {gy:+.2f}, yaw={gyaw:+.2f}rad)", flush=True)
        send_fut = self.client.send_goal_async(goal, feedback_callback=on_fb)
        rclpy.spin_until_future_complete(self, send_fut, timeout_sec=5.0)
        gh = send_fut.result()
        if not gh or not gh.accepted:
            print('[goal] ERROR: Goal rejected')
            return 3

        res_fut = gh.get_result_async()
        t0 = time.time()
        while not res_fut.done():
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.time() - t0 > timeout_s:
                print(f'[goal] TIMEOUT after {timeout_s:.1f}s; canceling goal')
                cancel_fut = gh.cancel_goal_async()
                rclpy.spin_until_future_complete(self, cancel_fut, timeout_sec=2.0)
                return 4

        status = res_fut.result().status
        dt_elapsed = time.time() - t0
        ok = (status == GoalStatus.STATUS_SUCCEEDED)
        print(f"[goal] Result status={status} ({'SUCCEEDED' if ok else 'FAILED'}) in {dt_elapsed:.2f}s", flush=True)
        return 0 if ok else 1

rclpy.init()
node = GoalSender()
rc = 1
try:
    rc = node.run()
finally:
    node.destroy_node()
    rclpy.shutdown()
sys.exit(rc)
EOF
)

if docker ps --format '{{.Names}}' | grep -qx "${CONTAINER_NAME}"; then
  docker exec "${CONTAINER_NAME}" bash -c \
    "source /opt/ros/humble/setup.bash && source /ws/install/setup.bash && python3 -c $(printf '%q' "${PY_CMD}") ${GOAL_X} ${GOAL_Y} ${GOAL_YAW} ${TIMEOUT_SEC}"
else
  docker run --rm --entrypoint /bin/bash --network host -v "${REPO_DIR}:/ws" "${IMAGE}" -c \
    "source /opt/ros/humble/setup.bash && source /ws/install/setup.bash && python3 -c $(printf '%q' "${PY_CMD}") ${GOAL_X} ${GOAL_Y} ${GOAL_YAW} ${TIMEOUT_SEC}"
fi
