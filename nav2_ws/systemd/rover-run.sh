#!/usr/bin/env bash
# Entry point for the rover's systemd services (see install.sh).
#   rover-run.sh sensors          IMU, LiDAR, filters, browser page on :8090   (rover-sensors.service)
#   rover-run.sh drive real       Nav2, gate, pot driver with the real DAC    (rover-drive.service)
#   rover-run.sh drive dryrun     the same with the mock DAC: never moves     (rover-drive-dryrun.service)
# ROS 2 Humble's setup scripts read unset variables, so no `set -u`.
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$here/../truck_env.sh"
case "${1:-}" in
  sensors) exec ros2 launch truck_hw sensors.launch.py ;;
  drive)
    case "${2:-}" in
      real)   exec ros2 launch truck_hw drive.launch.py ;;
      dryrun) exec ros2 launch truck_hw drive.launch.py backend:=mock ;;
    esac ;;
esac
echo "usage: $0 sensors | drive real | drive dryrun" >&2
exit 2
