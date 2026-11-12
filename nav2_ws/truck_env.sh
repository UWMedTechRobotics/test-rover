#!/usr/bin/env bash
# Truck simulation environment. Source it in every truck terminal:
#   cd ~/mtr-lidar-starter && source nav2_ws/truck_env.sh
# Independent of VRX and of the boat's env.sh; changes only the sourcing terminal.
TRUCK_NAV_WS=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source /opt/ros/jazzy/setup.bash
# Same transport settings as the starter's run.sh: the default shared-memory segment drops
# LiDAR frames. Use them in every terminal that talks to the truck (RViz, teleop, ros2 topic).
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$TRUCK_NAV_WS/../config/fastdds.xml"
if test -f "$TRUCK_NAV_WS/install/local_setup.bash"; then
  source "$TRUCK_NAV_WS/install/local_setup.bash"
fi
