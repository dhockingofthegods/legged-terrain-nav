#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
if [[ -n "${PYTHON_BIN:-}" ]]; then
  PY_BIN="${PYTHON_BIN}"
elif [[ -x "${HOME}/.venv/bin/python" ]]; then
  PY_BIN="${HOME}/.venv/bin/python"
else
  PY_BIN="$(command -v python3)"
fi

if [[ -n "${ROS2_DOCKER_IMAGE:-}" ]]; then
  IMAGE="${ROS2_DOCKER_IMAGE}"
elif docker image inspect legged-terrain-nav:humble >/dev/null 2>&1; then
  IMAGE="legged-terrain-nav:humble"
elif docker image inspect g1nav_nav2:latest >/dev/null 2>&1; then
  IMAGE="g1nav_nav2:latest"
else
  IMAGE="legged-terrain-nav:humble"
fi

ROBOT="g1"
SCENE="bench_00_flat"
USE_RVIZ="false"
USE_GUI="true"
CONTAINER_NAME="legged_nav_ros2"
EXTRA_SIM_ARGS=()

POSITIONAL=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --rviz)
      USE_RVIZ="true"
      shift
      ;;
    --no-gui)
      USE_GUI="false"
      shift
      ;;
    --name)
      CONTAINER_NAME="$2"
      shift 2
      ;;
    --duration)
      EXTRA_SIM_ARGS+=(--duration "$2")
      shift 2
      ;;
    *)
      POSITIONAL+=("$1")
      shift
      ;;
  esac
done

if [[ ${#POSITIONAL[@]} -ge 1 ]]; then ROBOT="${POSITIONAL[0]}"; fi
if [[ ${#POSITIONAL[@]} -ge 2 ]]; then SCENE="${POSITIONAL[1]}"; fi

if [[ "${USE_GUI}" == "true" ]]; then
  EXTRA_SIM_ARGS+=(--gui)
fi

cleanup() {
  echo "[closed-loop] Stopping ROS 2 Nav2 container (${CONTAINER_NAME})..."
  docker rm -f "${CONTAINER_NAME}" >/dev/null 2>&1 || true
}
trap cleanup EXIT INT TERM

docker rm -f "${CONTAINER_NAME}" >/dev/null 2>&1 || true

DOCKER_ARGS=(
  run -d --rm
  --entrypoint /bin/bash
  --network host
  --name "${CONTAINER_NAME}"
  -v "${REPO_DIR}:/ws"
)

if [[ "${USE_RVIZ}" == "true" ]]; then
  xhost +local:docker >/dev/null 2>&1 || true
  DOCKER_ARGS+=(
    -e "DISPLAY=${DISPLAY:-:0}"
    -e "QT_X11_NO_MITSHM=1"
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw
  )
fi

echo "[closed-loop] Starting ROS 2 Humble relay + Nav2 stack (${ROBOT}, rviz=${USE_RVIZ})..."
docker "${DOCKER_ARGS[@]}" "${IMAGE}" -c "
  set -e
  source /opt/ros/humble/setup.bash
  source /ws/install/setup.bash
  python3 /ws/sim_mujoco/mujoco_ros2_bridge/sim_tcp_ros2_relay.py --robot ${ROBOT} &
  exec ros2 launch legged_nav_bringup legged_terrain_nav.launch.py \
    robot:=${ROBOT} odom_source:=sim rviz:=${USE_RVIZ}
" >/dev/null

# Wait briefly for TCP relay port 9870
for _ in $(seq 1 30); do
  if python3 -c "import socket; s=socket.socket(); s.settimeout(0.2); s.connect(('127.0.0.1', 9870)); s.close()" 2>/dev/null; then
    break
  fi
  sleep 0.25
done

echo "[closed-loop] Starting Host MuJoCo RL Simulator (${ROBOT}, scene=${SCENE}, gui=${USE_GUI})..."
echo "[closed-loop] Send a goal in another terminal with: ./scripts/send_nav_goal.sh 2.2 0.4 0.0"
"${PY_BIN}" "${REPO_DIR}/sim_mujoco/mujoco_ros2_bridge/mujoco_g1_bridge.py" \
  --robot "${ROBOT}" \
  --scene "${SCENE}" \
  --relay \
  "${EXTRA_SIM_ARGS[@]}"
