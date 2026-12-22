#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [ ! -f /opt/ros/jazzy/setup.bash ] || [ ! -f "$ROOT/install/setup.bash" ]; then
  echo 'First run ./scripts/install_ubuntu.sh or build the ROS 2 workspace.'; exit 1
fi
source /opt/ros/jazzy/setup.bash
source "$ROOT/install/setup.bash"
# Dedicated local domain; all project commands are simulation-only.
export ROS_DOMAIN_ID="${RADSCOUT_SIM_DOMAIN_ID:-76}"
export ROS_LOCALHOST_ONLY=1
export GZ_PARTITION="${RADSCOUT_GZ_PARTITION:-radscout_sim_${USER:-local}}"
exec ros2 launch radscout_bringup simulation.launch.py "$@"
