#!/usr/bin/env bash
# Install the rover's services. Run once on the Pi, from anywhere:
#   sudo nav2_ws/systemd/install.sh                 # services + boot start
#   sudo nav2_ws/systemd/install.sh --rename-hotspot mtr-rover   # also rename the hotspot SSID
#
# rover-sensors.service        starts at boot: sensors + browser page on :8090
# rover-drive.service          real DAC  } started / stopped from the page's Start / Stop button,
# rover-drive-dryrun.service   mock DAC  } never at boot
# /etc/sudoers.d/rover-drive   lets the page start / stop exactly those two services, nothing else.
set -euo pipefail
[[ $EUID -eq 0 ]] || { echo "run with sudo" >&2; exit 1; }
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo="$(cd -- "$here/../.." && pwd)"
user="${SUDO_USER:-$(stat -c %U "$repo")}"

for unit in rover-sensors rover-drive rover-drive-dryrun; do
  sed -e "s#@REPO@#$repo#g" -e "s#@USER@#$user#g" "$here/$unit.service" > "/etc/systemd/system/$unit.service"
done

rules=/etc/sudoers.d/rover-drive
tmp="$(mktemp)"
{
  echo "# The rover browser page (truck_viz, user $user) may start and stop ONLY the drive layers."
  for verb in start stop; do
    for unit in rover-drive rover-drive-dryrun; do
      echo "$user ALL=(root) NOPASSWD: /usr/bin/systemctl --no-ask-password $verb $unit.service"
    done
  done
} > "$tmp"
visudo -cf "$tmp" >/dev/null && install -m 0440 "$tmp" "$rules"
rm -f "$tmp"

if [[ "${1:-}" == "--rename-hotspot" && -n "${2:-}" ]]; then
  ap="$(nmcli -t -f NAME,TYPE con show | awk -F: '$2=="802-11-wireless" && $1 ~ /-ap$/ {print $1; exit}')"
  if [[ -n "$ap" ]]; then
    nmcli con modify "$ap" 802-11-wireless.ssid "$2" connection.id "$2-ap"
    echo "Hotspot $ap is now SSID $2 (reconnects with the new name on its next restart or reboot)."
  fi
fi

systemctl daemon-reload
systemctl enable rover-sensors.service
echo "Installed. Start now:   sudo systemctl start rover-sensors"
echo "Logs:                   journalctl -u rover-sensors -u rover-drive -u rover-drive-dryrun -f"
echo "Stop anything you started by hand on port 8090 first (ros2 launch ... sensors / real)."
