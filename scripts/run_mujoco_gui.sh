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

ROBOT="${1:-g1}"
SCENE="${2:-bench_00_flat}"
shift $(( $# > 0 ? 1 : 0 )) || true
shift $(( $# > 0 ? 1 : 0 )) || true

HAS_CMD=0
for arg in "$@"; do
  if [[ "${arg}" == "--cmd" ]]; then
    HAS_CMD=1
    break
  fi
done

EXTRA_ARGS=("$@")
if [[ "${HAS_CMD}" -eq 0 ]]; then
  EXTRA_ARGS=(--demo-waypoints "${EXTRA_ARGS[@]}")
fi

echo "Launching MuJoCo 3D GUI: robot=${ROBOT} scene=${SCENE} python=${PY_BIN}"
exec "${PY_BIN}" "${REPO_DIR}/sim_mujoco/mujoco_ros2_bridge/mujoco_g1_bridge.py" \
  --robot "${ROBOT}" \
  --scene "${SCENE}" \
  --gui \
  "${EXTRA_ARGS[@]}"
