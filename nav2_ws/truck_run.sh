#!/usr/bin/env bash
# Headless truck simulation: Gazebo server, truck, bridges, robot model, LiDAR self-filter.
# Launch arguments pass through, e.g. bash nav2_ws/truck_run.sh lidar_full_res:=false payload_mass:=0.8
# Ctrl+C stops the whole process group (same session wrapper as the boat).
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/truck_env.sh"
exec python3 "$TRUCK_NAV_WS/session.py" ros2 launch truck_sim truck.launch.py "$@"
