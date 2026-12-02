#!/usr/bin/env bash
# Truck simulation environment. Source it in every truck terminal:
#   cd ~/mtr-lidar-starter && source nav2_ws/truck_env.sh
# Independent of VRX and of the boat's env.sh; changes only the sourcing terminal.
TRUCK_NAV_WS=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
# Jazzy (laptop simulation) or Humble (Orange Pi on Ubuntu 22.04, see truck_hw real.launch.py).
if test -f /opt/ros/jazzy/setup.bash; then
  source /opt/ros/jazzy/setup.bash
else
  source /opt/ros/humble/setup.bash
  # The Pi's LiDAR driver (seyond_mapping) lives in its own workspace.
  SEYOND_WS="${SEYOND_WS:-$HOME/lidar/inno-lidar-sdk/ros2_mapping_ws}"
  if test -f "$SEYOND_WS/install/local_setup.bash"; then
    source "$SEYOND_WS/install/local_setup.bash"
  fi
fi
# Same transport settings as the starter's run.sh: the default shared-memory segment drops
# LiDAR frames. Use them in every terminal that talks to the truck (RViz, teleop, ros2 topic).
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$TRUCK_NAV_WS/../config/fastdds.xml"
# small_gicp / KISS-ICP (LiDAR odometry for localization:=sensors) are not in apt; they live in
# this git-ignored folder so the system Python is untouched. Install with the command in README_truck.md.
if test -d "$TRUCK_NAV_WS/.deps/truck_python"; then
  export PYTHONPATH="$TRUCK_NAV_WS/.deps/truck_python:${PYTHONPATH:-}"
fi
if test -f "$TRUCK_NAV_WS/install/local_setup.bash"; then
  source "$TRUCK_NAV_WS/install/local_setup.bash"
fi
