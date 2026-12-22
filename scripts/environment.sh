#!/usr/bin/env bash
# Source this in every terminal used for the isolated simulator.
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$ROOT/install/setup.bash"
export ROS_DOMAIN_ID="${RADSCOUT_SIM_DOMAIN_ID:-76}"
export ROS_LOCALHOST_ONLY=1
export GZ_PARTITION="${RADSCOUT_GZ_PARTITION:-radscout_sim_${USER:-local}}"
