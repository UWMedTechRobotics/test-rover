#!/usr/bin/env bash
# Run a truck mission N times, each from a fresh headless simulation, and summarise the results.
#   bash nav2_ws/truck_repeat_mission.sh [runs] [mission arguments...]
# With no mission arguments it runs config/mission_course.yaml. Environment:
#   LOCALIZATION=sensors|ground_truth (default sensors), WORLD_CONFIG=/path (default world_room.yaml),
#   NAV_ARGS="extra launch args", MISSION_TIMEOUT=seconds (default 300).
# Results: nav2_ws/truck_results/<timestamp>/run<N>.json and run<N>.launch.log.
# Do not run it while another simulation (truck or boat) is running.
ws="$(cd -- "$(dirname -- "$0")" && pwd)"
source "$ws/truck_env.sh"  # ROS setup files do not tolerate `set -u`.
set -uo pipefail
runs="${1:-5}"
shift || true
share="$(ros2 pkg prefix truck_sim)/share/truck_sim"
[ "$#" -gt 0 ] || set -- --file "$share/config/mission_course.yaml"
localization="${LOCALIZATION:-sensors}"
world="${WORLD_CONFIG:-$share/config/world_room.yaml}"
out="$ws/truck_results/$(date +%Y%m%d-%H%M%S)"
mkdir -p "$out"
if pgrep -f '[g]z sim' >/dev/null; then
  echo "A Gazebo simulation is already running (pgrep -af 'gz sim'); stop it first." >&2
  exit 2
fi
estimate=""
[ "$localization" = sensors ] && estimate="--estimate-topic /odometry/filtered"

launch_pid=""
stop_launch() {
  [ -n "$launch_pid" ] || return 0
  kill -INT -- "-$launch_pid" 2>/dev/null
  for _ in $(seq 1 20); do kill -0 -- "-$launch_pid" 2>/dev/null || break; sleep 1; done
  kill -KILL -- "-$launch_pid" 2>/dev/null
  launch_pid=""
}
trap stop_launch EXIT

failed=0
for run in $(seq 1 "$runs"); do
  echo "=== Run $run of $runs (localization=$localization) ==="
  log="$out/run$run.launch.log"
  # shellcheck disable=SC2086
  setsid ros2 launch truck_sim navigation.launch.py "localization:=$localization" \
    "world_config:=$world" ${NAV_ARGS:-} > "$log" 2>&1 &
  launch_pid=$!
  for _ in $(seq 1 90); do
    grep -q "Managed nodes are active" "$log" && break
    grep -qE "process has died|Traceback" "$log" && break
    sleep 1
  done
  if ! grep -q "Managed nodes are active" "$log"; then
    echo "  launch did not come up; see $log"
    failed=$((failed + 1)); stop_launch; sleep 3; continue
  fi
  sleep 5  # let localization and the costmaps settle
  # shellcheck disable=SC2086
  timeout "${MISSION_TIMEOUT:-300}" ros2 run truck_sim mission "$@" --arm $estimate \
    --world-config "$world" --timeout "${MISSION_TIMEOUT:-300}" --json "$out/run$run.json" \
    2>&1 | grep -E '^MISSION' | cut -c1-200
  [ "${PIPESTATUS[0]}" -eq 0 ] || failed=$((failed + 1))
  stop_launch
  sleep 3
done

python3 - "$out" <<'PY'
import glob, json, os, sys
rows = []
for path in sorted(glob.glob(os.path.join(sys.argv[1], 'run*.json')), key=lambda p: int(os.path.basename(p)[3:-5])):
    rows.append((os.path.basename(path)[3:-5], json.load(open(path))))
print(f"\n{'run':4}{'result':8}{'status':11}{'time s':>8}{'min gap m':>10}{'collision':>10}{'worst wp m':>11}{'loc err m':>10}")
for run, r in rows:
    gap = r.get('min_clearance_m')
    worst = max(r.get('closest_to_waypoints_m') or [float('nan')])
    print(f"{run:4}{'PASS' if r['success'] else 'FAIL':8}{str(r.get('status'))[:10]:11}{r.get('time_s', float('nan')):8.1f}"
          f"{'-' if gap is None else format(gap, '.3f'):>10}{str(r.get('collision')):>10}{worst:11.3f}"
          f"{('-' if 'loc_max_pos_err_m' not in r else format(r['loc_max_pos_err_m'], '.3f')):>10}")
ok = [r for _, r in rows if r['success']]
gaps = [r['min_clearance_m'] for _, r in rows if r.get('min_clearance_m') is not None]
print(f"\nsuccess {len(ok)}/{len(rows)}; collisions {sum(bool(r.get('collision')) for _, r in rows)}; "
      f"closest approach {min(gaps):.3f} m" if gaps else f"\nsuccess {len(ok)}/{len(rows)}")
if ok:
    print(f"time per successful run: {min(r['time_s'] for r in ok):.1f}-{max(r['time_s'] for r in ok):.1f} s")
PY
echo "$((runs - failed)) of $runs runs passed. Details: $out"
[ "$failed" -eq 0 ]
