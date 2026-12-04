#!/usr/bin/env bash
set -u

GREEN='\033[0;32m'
YELLOW='\033[1;33m'
RED='\033[0;31m'
BOLD='\033[1m'
NC='\033[0m'

pass() { printf "  [${GREEN}PASS${NC}] %s\n" "$1"; }
warn() { printf "  [${YELLOW}WARN${NC}] %s\n" "$1"; }
fail() { printf "  [${RED}FAIL${NC}] %s\n" "$1"; }

echo -e "${BOLD}=== legged-terrain-nav Environment Readiness Audit ===${NC}"
echo "Date: $(date -Is)"
echo

echo -e "${BOLD}[1] OS, CPU, RAM & GPU${NC}"
OS_NAME=$(grep PRETTY_NAME /etc/os-release 2>/dev/null | cut -d'"' -f2)
CPU_CORES=$(nproc)
MEM_TOTAL_GB=$(free -g | awk '/^Mem:/{print $2}')
pass "OS: ${OS_NAME:-Unknown} | CPU threads: ${CPU_CORES} | RAM: ${MEM_TOTAL_GB} GiB"

if command -v nvidia-smi >/dev/null 2>&1; then
  GPU_INFO=$(nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv,noheader 2>/dev/null | head -n 1)
  pass "NVIDIA GPU: $GPU_INFO"
else
  warn "No NVIDIA GPU detected (EGL offscreen rendering will fall back to CPU/Mesa)"
fi

echo -e "\n${BOLD}[2] Disk Space${NC}"
for mnt in "/" "/home"; do
  AVAIL_KB=$(df -k "$mnt" 2>/dev/null | awk 'NR==2{print $4}')
  AVAIL_HR=$(df -h "$mnt" 2>/dev/null | awk 'NR==2{print $4 " free (" $5 " used)"}')
  if [ -n "$AVAIL_KB" ] && [ "$AVAIL_KB" -lt 2621440 ]; then
    fail "Mount $mnt: $AVAIL_HR (< 2.5 GB critical threshold)"
  elif [ -n "$AVAIL_KB" ]; then
    pass "Mount $mnt: $AVAIL_HR"
  fi
done

echo -e "\n${BOLD}[3] Docker & ROS 2 Nav2 Image${NC}"
if command -v docker >/dev/null 2>&1; then
  pass "Docker: $(docker --version)"
  if docker image inspect legged-terrain-nav:humble >/dev/null 2>&1; then
    pass "Docker image legged-terrain-nav:humble present locally"
  elif docker image inspect g1nav_nav2:latest >/dev/null 2>&1; then
    pass "Docker image g1nav_nav2:latest present locally (ROS 2 Humble + Nav2 + BT.CPP v3)"
  else
    warn "legged-terrain-nav:humble not found; run 'docker compose -f docker/docker-compose.yml build'"
  fi
else
  fail "Docker not installed"
fi

echo -e "\n${BOLD}[4] MuJoCo Python Environment & Unitree MJCF Assets${NC}"
if [[ -n "${PYTHON_BIN:-}" ]]; then
  MUJOCO_PY="${PYTHON_BIN}"
elif [[ -x "${HOME}/.venv/bin/python" ]]; then
  MUJOCO_PY="${HOME}/.venv/bin/python"
elif [[ -x "${HOME}/miniconda3/envs/mujoco_env/bin/python" ]]; then
  MUJOCO_PY="${HOME}/miniconda3/envs/mujoco_env/bin/python"
else
  MUJOCO_PY="$(command -v python3 || true)"
fi

if [ -n "$MUJOCO_PY" ] && [ -x "$MUJOCO_PY" ]; then
  VER=$("$MUJOCO_PY" -c "import mujoco, numpy, scipy; print(f'mujoco={mujoco.__version__}, numpy={numpy.__version__}, scipy={scipy.__version__}')" 2>/dev/null || true)
  if [ -n "$VER" ]; then
    pass "MuJoCo Python ($MUJOCO_PY): $VER"
  else
    warn "Python ($MUJOCO_PY) missing mujoco/numpy/scipy (install sim_mujoco/requirements.txt)"
  fi
else
  warn "MuJoCo Python environment not found"
fi

UNITREE_DIR="${UNITREE_MUJOCO_DIR:-${HOME}/unitree_mujoco}"
MENAGERIE_DIR="${MUJOCO_MENAGERIE_DIR:-${HOME}/mujoco_menagerie}"
G1_XML="${UNITREE_DIR}/unitree_robots/g1/g1_23dof.xml"
GO2_XML="${MENAGERIE_DIR}/unitree_go2/go2.xml"
[ -f "$G1_XML" ] && pass "Unitree G1 MJCF: $G1_XML" || warn "Missing $G1_XML (set UNITREE_MUJOCO_DIR)"
[ -f "$GO2_XML" ] && pass "Unitree Go2 MJCF: $GO2_XML" || warn "Missing $GO2_XML (set MUJOCO_MENAGERIE_DIR)"

echo -e "\n${BOLD}[5] Project 2 Integration Target (legged-lio-slam)${NC}"
LIO_DIR="${LEGGED_LIO_SLAM_DIR:-${HOME}/legged-lio-slam}"
if [ -d "$LIO_DIR" ]; then
  pass "Project 2 workspace found at $LIO_DIR"
else
  warn "Project 2 workspace not found at $LIO_DIR (optional; set LEGGED_LIO_SLAM_DIR)"
fi

echo -e "\n${BOLD}Audit complete.${NC}"
