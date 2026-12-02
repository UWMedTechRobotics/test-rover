#!/usr/bin/env bash
# Sources ROS 2 + the lidar workspace, then runs lidar_stop.py (which starts the lidar driver).
set +u
source /opt/ros/humble/setup.bash
source "$HOME/lidar/inno-lidar-sdk/ros2_mapping_ws/install/setup.bash"
exec python3 "$(dirname "$(readlink -f "$0")")/lidar_stop.py" "$@"
