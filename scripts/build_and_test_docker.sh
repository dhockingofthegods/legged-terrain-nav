#!/usr/bin/env bash
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -n "${ROS2_DOCKER_IMAGE:-}" ]]; then
  IMAGE="${ROS2_DOCKER_IMAGE}"
elif docker image inspect legged-terrain-nav:humble >/dev/null 2>&1; then
  IMAGE="legged-terrain-nav:humble"
elif docker image inspect g1nav_nav2:latest >/dev/null 2>&1; then
  IMAGE="g1nav_nav2:latest"
else
  IMAGE="legged-terrain-nav:humble"
fi
JOBS="${COLCON_JOBS:-$(nproc)}"

echo "[build_and_test_docker] Using image: ${IMAGE}"
echo "[build_and_test_docker] Workspace: ${REPO_DIR}"

docker run --rm --entrypoint /bin/bash \
  -u "$(id -u):$(id -g)" \
  -e HOME=/tmp \
  -v "${REPO_DIR}:/ws" \
  -w /ws \
  "${IMAGE}" -c "
    set -eo pipefail
    source /opt/ros/humble/setup.bash
    colcon build \
      --base-paths /ws/src \
      --build-base /ws/build \
      --install-base /ws/install \
      --parallel-workers ${JOBS} \
      --cmake-args -DCMAKE_BUILD_TYPE=Release
    source /ws/install/setup.bash
    colcon test \
      --base-paths /ws/src \
      --build-base /ws/build \
      --install-base /ws/install \
      --event-handlers console_direct+ \
      --ctest-args --output-on-failure
    colcon test-result --test-result-base /ws/build --verbose
  "
