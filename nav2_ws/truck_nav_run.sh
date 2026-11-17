#!/usr/bin/env bash
# Headless truck simulation + Nav2 + arming gate. Starts DISARMED.
# Arguments pass through, e.g. bash nav2_ws/truck_nav_run.sh localization:=sensors rviz:=true
# Ctrl+C stops the whole process group (same session wrapper as the boat).
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/truck_env.sh"
exec python3 "$TRUCK_NAV_WS/session.py" ros2 launch truck_sim navigation.launch.py "$@"
