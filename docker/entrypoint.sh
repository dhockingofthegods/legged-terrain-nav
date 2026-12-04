#!/usr/bin/env bash
set -e

if [ -f "/opt/ros/${ROS_DISTRO:-humble}/setup.bash" ]; then
  # shellcheck disable=SC1090
  source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
fi

if [ -f "/ws/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "/ws/install/setup.bash"
fi

exec "$@"
