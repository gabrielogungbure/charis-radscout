#!/usr/bin/env bash
# Select exactly one motion stack and world. Run acceptance/build first.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=radscout_standing
case "${1:-dynamic}" in
    dynamic) exec ros2 launch radscout_control dynamic_drive.launch.py ;;
    survey) exec ros2 launch radscout_control mission.launch.py mobility:=survey ;;
    mission) exec ros2 launch radscout_control mission.launch.py mobility:=dynamic ;;
    crawl) exec ros2 launch radscout_control teleop.launch.py gait:=adaptive ;;
    *) echo "Usage: bash scripts/launch_drive.sh [dynamic|mission|survey|crawl]";exit 2 ;;
esac
