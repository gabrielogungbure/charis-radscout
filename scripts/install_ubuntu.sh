#!/usr/bin/env bash
# Install official distro packages only; never download or execute remote scripts.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [ "$(id -u)" = 0 ]; then echo 'Run as your normal Ubuntu user (the script uses sudo for apt).'; exit 1; fi
. /etc/os-release
if [ "${ID:-}" != ubuntu ] || [ "${VERSION_ID:-}" != 24.04 ]; then
  echo 'This installer targets Ubuntu 24.04 Noble with ROS 2 Jazzy.'; exit 1
fi
if ! apt-cache show ros-jazzy-ros-gz >/dev/null 2>&1; then
  cat <<'MSG'
ROS 2 Jazzy apt packages are not available in your configured sources.
Follow the official ROS 2 Jazzy Ubuntu installation guide first:
https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
Then rerun this script. No third-party apt source will be added automatically.
MSG
  exit 1
fi
echo 'Installing Jazzy, matching Gazebo Harmonic vendor packages, controllers and build tooling...'
sudo apt update
sudo apt install -y ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-controllers ros-jazzy-xacro ros-jazzy-slam-toolbox \
  python3-colcon-common-extensions python3-rosdep python3-yaml build-essential
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then sudo rosdep init; fi
# ROS setup scripts may refer to unset environment variables.
set +u
source /opt/ros/jazzy/setup.bash
set -u
rosdep update
cd "$ROOT"
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --symlink-install --executor sequential
echo 'Build complete. Launch with: ./scripts/run_simulation.sh'
