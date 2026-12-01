# Truck simulation progress

## 2026-11-25 (later): Orange Pi 5 Plus, Seyond driver, 256 x 192

Full resolution is now 256 x 192: Seyond's SDK (inno-lidar-sdk, `kHBHTableSize`/`kHBVTableSize`) uses
that grid for the Hummingbird D1 and clips to +/-70 x +/-50 deg. (255 below came from 140 / 0.55.) One
8-click run: 8/8, mean / max position error 0.039 / 0.109 m, 10 Hz, 0 approach stops.
Added `nav2_ws/setup_orangepi.sh` (only its "not on a Pi" refusal and its package names were checked; it
has not been run on a Pi), `truck_hw/config/seyond.yaml` and the Seyond driver in `real.launch.py`.
Read but not built or run: seyond_ros_driver v1.0.5. It lists D1 and Jazzy; the D1R is not named.

## 2026-11-25: full-resolution LiDAR by default; real-truck package

**LiDAR:** 255 x 192 (0.55 x 0.52 deg, 10 Hz: a retailer's D1R table, no manufacturer datasheet found)
is now the default; `lidar_full_res:=false` gives 128 x 96. The odometry's `min_points` is 80 at
full resolution and scaled with the rays, so it means the same visible area as before. 8-click test:

| | 128 x 96 | 255 x 192 |
|---|---|---|
| Runs without interruption | 3: 8/8, 8/8, 7/8 | 4: 8/8 each |
| Mean position error per run | 0.136, 0.038, 0.051 m | 0.022, 0.106, 0.033, 0.048 m |
| Max position error per run | 0.296, 0.119, 0.120 m | 0.079, 0.222, 0.090, 0.180 m |
| LiDAR odometry delay (mean) | 16-18 ms | 28-30 ms |
| Sim speed / LiDAR rate | 0.83-0.88 / 10 Hz | 0.80-0.85 / 10 Hz |

Too few runs, and random BNO055 errors per run, so no accuracy gain is claimed. One more run at each
resolution is left out because the laptop slept mid-click (lo2; hi4: mean error 0.189, max 0.435 m).
`hi1` used min_points 20. The failed low-resolution click, (1.22, -0.51), is the known goal beside cone_low.
**The false approach stop is not fixed:** it recurred once at 128 x 96 (closing 0.47 m/s at 0.25 m, own
speed 0.13 m/s), with the 2026-11-18 guards in place. None in the full-resolution runs.

**Real truck:** new package `truck_hw` (DAC instead of the remote's pots): see
`nav2_ws/README_real_truck.md`. Never run on real hardware. Tests there: 33 passed; truck_sim 59 passed.
`navigation.launch.py` gained `gate_cmd_out`, `waypoints` gained `--real`.

Unit tests need `source nav2_ws/truck_env.sh`: with only ROS sourced, the skipped small_gicp test makes
the launch_testing pytest plugin skip the whole folder ("1 skipped").

## 2026-11-18 (evening): hand testing, stuck BackUp, 2D local costmap

Hand test (user dragging the box in Gazebo) found two failures:
1. **Truck pinned near a wall, "Start occupied"**: the estimate was 1.1 m off (estimate
   (1.39, 2.35), truth (0.40, 1.93)). Not recorded, cause unknown (candidates: the box dragged
   near the truck corrupting the scan-to-map odometry, or single-wall degeneracy). A recorded
   second session (8 min, box dragged around) stayed within 0.082 m.
2. **Box 11 cm ahead of the front corner**: the first BackUp worked, then the recovery cleared the
   local costmap; that erased the free space behind (never seen again by the forward LiDAR), so
   every later BackUp refused ("Collision Ahead - Exiting DriveOnHeading") and the goal aborted.

Fix: the local costmap is now a 2D ObstacleLayer (clear along rays, then re-mark the same scan),
which removes a crossing obstacle's ghost track by itself, and the recovery no longer clears any
costmap. The global costmap stays 3D. Gate approach stop: pairs with an odometry jump (> 0.6 m/s,
> 3 rad/s) or closing > 4 m/s are ignored, after one unexplained stop (closing 5.4 m/s at 0.22 m)
in a static run; it did not recur in 2 recorded reruns, so the guard is a precaution, not a
confirmed fix.

Results: boxed case 2/2 reached; walker 1.2 m/s 2/2 reached with the truck stopped (0-0.05 m/s);
pop-in 0.35 m, pop-in 0.8 m, crossing 0.4 m/s, ghost: reached. Static 8-click: 8/8 in 3 runs
(one false approach stop in total, before the guard), localization max 0.08-0.25 m.
Unit tests: 57 passed. Also: `TRUCK_GUI_GPU=NVIDIA` option for the Gazebo window scripts.

## 2026-11-18 (later): moving obstacles

Test with a Gazebo-moved 0.3 x 0.3 x 0.5 m box (truck sees it via LiDAR only; ground truth only
measures the gap), truck at 0.3 m/s down the free y = 1.5 lane. First run found three problems:
a box appearing 0.35 m ahead made Nav2 give up (3 instant "collision ahead" retries); a box
walking in at 1.2 m/s hit the truck at full speed (the gate only looked at the swept strip
ahead); and a removed obstacle stayed marked ("ghost").

Changes:
- **Recovery** (`to_pose.xml`, up to 5 times): wait 2 s, back up 0.25 m (`behavior_server`
  BackUp, new node), clear the local costmap, replan forward first. Backing up must come before
  the clear: clearing first made the space behind "unknown" and BackUp refused ("Collision
  Ahead - Exiting DriveOnHeading"). The local clear is needed because a crossing obstacle leaves
  its whole track marked above LiDAR height, where no ray clears it; without it the 1.2 m/s run
  failed after the stop (6 x collision ahead).
- **Approaching-obstacle stop** in `cmd_gate` (`core.approaching_obstacle`, unit-tested): 16
  directions around the footprint, previous scan moved into the current frame with EKF odometry,
  only points that were inside the previous field of view; stop 1 s if closing > 0.4 m/s and time
  to contact < 1 s within 1 m, on 2 scans in a row.

Final run (one per scenario except where noted):

| Scenario | Result | Gap |
|---|---|---|
| Box appears 0.35 m ahead | reached (stop, wait, back up 0.25 m, around) | 0.15 m |
| Box walks in at 1.2 m/s, aimed at the truck (3 runs) | truck stopped (0.00 m/s) when it arrived; reached all 3 | 0 (walked into the stopped truck) |
| Box appears 0.8 m ahead | reached | 0.25 m |
| Box crosses at 0.4 m/s | approach stop, back up, reached | 0.15 m |
| Box vanishes beside the truck | reached; 18/25 cells still marked (global ghost) | 0.22 m |
| Static 8-click test | 8/8, **0 approach stops**, 0 reverse, check_no_cheat PASS, loc. max 0.074 m | - |

Unit tests: 56 passed. Not done: global-costmap ghosts (option C), anything from behind,
tracking/prediction, repeated runs per scenario, the real truck.

## 2026-11-18: reverse only when needed; single-wall degeneracy

User report: "it's reversing when not needed, it looks stupid". Two causes, both measured:

1. **Planner jogs.** Planning every path with REEDS_SHEPP added 5-10 cm reverse moves at the
   start of ordinary paths: for 3 of 8 test clicks, no arrival heading had a jog-free path.
   reverse_penalty 10 and 30 did not remove them. Now two planners: `GridBased` (DUBIN) is always
   tried first; `GridBasedReverse` (REEDS_SHEPP) only if no forward path exists, or as the
   recovery after following failed (to back out when wedged). The click bridge does the same.
2. **Controller blips.** With forward-only paths, RPP with `allow_reversing` still reversed 11
   times (5-35 cm) in one run, whenever its lookahead point fell behind the truck (right after
   replans, near goals). The paths had no cusps. Now two RPP instances: `FollowPath` (never
   reverses) and `FollowPathReverse`; the behaviour tree picks the one matching the planner
   that produced the current path (`{controller}` on the blackboard).

Forward-first planning without a reverse recovery got wedged beside the low cone ("collision
ahead") and then failed every later goal (2/8), so the recovery is needed.

Single-wall degeneracy (seen in 2 of 5 runs during this work, 1 m and 2.9 m drift): facing one
wall, GICP cannot measure motion along it (weakest/strongest translation eigenvalue ~0.01, normally
0.5-0.96) and slid 2.4 m in about 1 s. Now the step along a weak direction comes from the decayed
motion prediction and every step is capped at 0.06 m per scan. Replaying the 2.9 m recording:
max 0.063 m. The node logs a warning while degenerate.

8-click room test (one run each):

| Setup | Reached | Reverse moves | Max loc. error |
|---|---|---|---|
| Reeds-Shepp everywhere (previous commit) | 8/8 | not counted | 0.057 m |
| Forward first, no reverse recovery | 2/8 | 0 | - |
| Forward first + reverse recovery, 4 runs | 8/8, 8/8, 7/8, 8/8 | 3 / - / 2 / 11 (5-35 cm blips) | 1.21 / 0.08 / 2.9 / 0.17 m |
| + RPP never reverses on forward paths + degeneracy handling, run 6 | 8/8 | 0 | 0.081 m |
| Same setup, run 7 | 7/7 driven* | 1 (15 cm back-out after collision ahead) | 0.037 m |

\* The first click came 8 s after launch, before the gate's "three fresh clouds and one second of
stable inputs"; arming was refused correctly. Test-script timing, not a navigation failure.

Unit tests: 50 passed (45 + 1 skipped without small_gicp / ROS).

Not tested: repeatability beyond these runs; a deliberate single-wall drive with speed changes;
anything appearing behind the truck while it backs out; the real truck.

## 2026-11-17 (later): VGICP LiDAR odometry; reversing on by default

KISS-ICP (point-to-point) under-read motion along walls, which broke reversing. Replaced by VGICP
from small_gicp (`truck_sim/gicp_odometry.py`, node `lidar_odometry`, config
`lidar_odometry.yaml`; `backend: kiss` keeps KISS-ICP for comparison). Same floor removal,
blind-scan hold and `/lidar_odom/tracking` flag as before.

Offline, same recorded bags, mean / max position error vs ground truth:

| Bag | KISS-ICP | VGICP (floor removed) |
|---|---|---|
| room, forward + reverse, 4.9 m | 0.132 / 0.389 m | 0.006 / 0.012 m |
| room, course drive, 4.3 m | 0.127 / 0.197 m | 0.002 / 0.006 m |
| open world.yaml, course, 5.1 m | 0.388 / 0.967 m | 0.548 / 2.512 m |
| open world.yaml, drive, 3.6 m | 0.675 / 1.955 m | 0.702 / 2.004 m |

Open areas stay poor with either (LiDAR often sees almost nothing); navigation uses the room.

Live, same fixed 8-click sequence in `world_room.yaml` (one run each):

| Setting | Reached | Driven (total) | Localization error (pose_error) |
|---|---|---|---|
| KISS-ICP, forward only (previous) | 5/8 | - | mean 0.135, max 0.321 m (7 m) |
| KISS-ICP, reversing | 1/8 | - | 0.37 m when stuck |
| VGICP, forward only | 8/8 | 34.2 m | not recorded (script error) |
| VGICP, reversing (new default) | 8/8 | 30.1 m | mean 0.017, max 0.057 m (30 m) |

Every goal stopped 0.09-0.17 m from the click (goal tolerance). No "Start occupied", "collision
ahead" or `lidar_odometry_lost` in either VGICP run. Reversing is now the default
(`reverse:=false` for forward only); it is blind (no LiDAR behind, the gate's obstacle stop is
forward-only, reverse capped at 0.15 m/s).

Also: `check_no_cheat` rescans for up to 15 s, because right after launch ROS discovery is
incomplete and it reported false FAILs (`_NODE_NAME_UNKNOWN_` publishing /tf, core nodes
"missing"); it PASSed on the same running system. It now imports rclpy only in `main()`, so
the unit tests run without ROS sourced (45 passed, 1 skipped; with small_gicp: 47 passed).

Not tested: repeatability (one run per setting), single-wall degeneracy on purpose, reversing
near obstacles that appear behind the truck, the real truck.

## 2026-11-17: reversing (option, off by default)

The real truck can reverse, so reversing was added: Hybrid-A* with REEDS_SHEPP (reverse costs
3x), RPP `allow_reversing`, and the gate allows reverse up to 0.15 m/s (signed speed, so backing
away from an obstacle ahead is not stopped; the LiDAR stop only covers forward motion because
the D1R cannot see behind). The click bridge counts reverse metres double when choosing headings.

Same 8-click test with reversing: **1/8** (forward only: 5/8). After a reverse manoeuvre near
box_long the estimate was 0.37 m off (estimate x 2.80, truth 2.43); obstacles were stored in the
wrong place, the truck's footprint "touched" them, and every plan failed ("Start occupied", 42x).

Localization check on a recorded forward/reverse drive (room, manual commands, offline KISS-ICP):
the error is not caused by reversing itself. Driving away from the start KISS-ICP under-read
travel by up to ~35 % (truth 0.42 m, estimate 0.13 m), and the error shrank again on returning
(0.39 -> 0.05 m). Predicting each scan from `/cmd_vel` did not help (mean 0.157 vs 0.132 m).
Likely cause: point-to-point ICP with LiDAR hits sliding along the walls. Fix candidate:
point-to-plane / GICP registration instead of KISS-ICP's.

So reversing is a launch option, `reverse:=true`, default off, until localization is fixed.
Unit tests: 45 passed.

## 2026-11-16 (evening): failed goals and loops

Reported: some clicks "failed to reach", and the truck looped before going somewhere.
Causes found in the logs and with planning-only requests (`ComputePathToPose`, no driving):

| Cause | Evidence | Fix |
|---|---|---|
| Fixed arrival heading (pointing from truck to goal) | Forward-only truck with 0.40 m turning radius must loop to reach it; from (2.67, -0.05), goal (0.46, 0.24) at 180 deg: no path, at 7 of 8 other headings: 4.8-5.8 m paths in 0.02 s | Click bridge plans 8-9 headings (Dubins-best + every 45 deg) and sends the shortest real path |
| Replanning every 1 s | Hybrid-A* returned different paths each time | Replan every 3 s, or when the goal changes / path is blocked |
| Recovery cleared both costmaps | Forward-only LiDAR never re-sees cleared side/rear obstacles; plans then ran through them | No clearing; recovery = replan from the current pose |
| Planning once only (tried in between) | Paths planned before obstacles were seen; RPP "collision ahead" | Periodic replanning (above) |
| RPP cutting corners | "collision ahead" aborts near obstacles | Lookahead 0.25-0.5 m (was 0.35-0.8) |

MPPI (Ackermann model) was tried instead of RPP and rejected: untuned, it drifted into cone_low
on the first goal and wedged the truck where no forward path existed (0/8 goals).

Evaluation: the same 8 clicks in sequence from a fresh start (room world, sensors only), sent
like the GUI plugin; "driven / shortest" = ground-truth distance driven / shortest forward-only
path (1.0 = no detour); measurement only.

| Version | Reached | Driven / shortest on successes |
|---|---|---|
| Before (fixed heading, 1 Hz replanning, costmap clearing) | user's run: 2 of 4 | not measured; loops reported |
| Dubins heading + replan only if invalid | 4/8 | 1.0-1.4 |
| + planner-chosen heading | 2/8 (stale paths -> "collision ahead") | 1.1-1.4 |
| + MPPI | 0/8 | - |
| **Planner-chosen heading + 3 s replanning + short RPP lookahead (committed)** | **5/8** | 1.0-1.6, one 2.2 (localization drift) |

The three remaining failures:
1. Goal (1.22, -0.51), 0.22 m from cone_low: the truck got within 0.12 m (true), then RPP
   "collision ahead" and the replan said "Start occupied" (footprint touching the inflated cone).
2. and 3. After the drive to (1.00, -1.50) along the right wall, localization had drifted
   2.9 m (truth (-0.53, -1.55), estimate (2.38, -2.26)), so the next goals were planned from a
   wrong place and failed. With mostly one flat wall in view, KISS-ICP cannot tell sliding along
   it (the same degeneracy as the floor). Not fixed.

Open decisions: allow reversing (the real truck can; the D1R cannot see behind, so reversing would
rely on the remembered costmap), and handle single-wall degeneracy in localization.

## 2026-11-16 (later): sensors-only localization fixed

The first cheat-free test failed because KISS-ICP never registered translation. Diagnosed on
recorded drives (offline KISS-ICP runs, scored against ground truth):

| Finding | Evidence |
|---|---|
| Floor is 98 % of each scan and holds ICP x/y at zero | 2.83 m drive: KISS-ICP 0.00 m. Floor removed (z > 0.04 m in base_link): course drive mean error 2.21 m -> 0.30 m |
| With only floor in view (0 points above it), nothing can be measured | course drive: blind 17-20 s and from 25 s; error jumps across each gap |
| The EKF extrapolates its velocity when KISS-ICP goes silent | `/odometry/filtered` drifted to (634, 199) m with the truck stopped at (1.9, 1.0) |
| Coasting through blind scans (constant speed + BNO055 yaw) | Rejected: helped a steady drive (0.68 -> 0.09 m mean), hurt one that slowed down (0.39 -> 0.43, max 1.6 m) |
| KISS-ICP settings (voxel 0.02-0.1, points per voxel, range, threshold, floor height) | Kept the defaults: none better on both the room and open-course drives |

Changes:
- `kiss_odometry` drops floor points (`min_height` 0.04 m). With fewer than 20 points above
  the floor it holds the last pose and publishes `/lidar_odom/tracking: false`.
- `cmd_gate` latches DISARMED after 1 s without tracking (`lidar_odometry_lost`); arming is refused
  while blind. In the open world this stopped the truck instead of letting it run off.
- New `world_room.yaml` (the course inside four 0.5 m walls), the default for
  `truck_nav_run.sh`, `mission` and `truck_repeat_mission.sh`. Manual driving keeps `world.yaml`.

Results, sensors only, room world (default launch; `check_no_cheat` PASS):

| Test | Result |
|---|---|
| `mission` goal (2.0, 0.8) | PASS, 11.0 s, 2.5 m, 0.03 m from goal, min clearance 0.124 m; localization error mean 0.25, max 0.35 m (KISS-ICP under-read the forward travel by 0.33 m) |
| `mission` goal (4.5, -1.2), continuing | PASS, 17.6 s, 4.31 m, min clearance 0.203 m |
| Click (3.0, -0.1) between the cubes | SUCCESS, true end position (3.10, -0.06) |
| Clicks (1.2, 0.9) then (3.5, 0.9) | Both SUCCESS; `pose_error` over 7.08 m: mean 0.135 m, max 0.321 m, final 0.074 m (1.0 %); heading mean 3.6 deg, max 6.5 deg |
| Open `world.yaml`, goal (2.0, 0.8) | Stopped by the gate (`lidar_odometry_lost`) at (0.65, 0.72) facing open floor; no runaway |

Clicks were sent with a script that publishes like the GUI plugin (one long-lived Gazebo
publisher). Two clicks sent with the one-shot `gz topic` CLI never reached the bridge
(discovery timing); the plugin keeps its publisher open, so it should not hit this, but a real
mouse click is still untested. Earlier ground-truth runs (A1-A3) and the course mission
(`mission_course.yaml`) have not been rerun with sensors; goals right next to obstacles still
fail in the planner/RPP as in A3 (seen again for goal (2.0, 0.0) beside box_long).

## 2026-11-16: cheating removed, click-to-navigate added

**Rule:** navigation may use only the D1R LiDAR (`/lidar/points`) and the BNO055 (`/bno055/imu`).
No GNSS, no wheel encoders. Ground truth may only be used to measure.

### Audit (subscriptions taken from the running graph, sensors mode)

TF chain: `map -> odom` static identity (`static_transform_publisher`), `odom -> base_link`
(`ekf_filter_node`), `base_link -> sensors/wheels` (`robot_state_publisher`). Before the fix the
default mode had `ground_truth_localization` publishing `odom -> base_link` from the true pose.

| Component | Inputs | Allowed / cheating | Fixed? |
|---|---|---|---|
| `ground_truth_localization` (TF odom -> base_link) | `/ground_truth/odom` | **Cheating** (was the default) | Yes: not started by default; only `localization:=ground_truth`, labelled cheating |
| `static_transform_publisher` (map -> odom) | none (identity) | Allowed | - |
| `ekf_filter_node` (TF odom -> base_link, `/odometry/filtered`) | `/lidar_odom`, `/bno055/imu` | Allowed | Now the default |
| `kiss_odometry` | `/lidar/points` | Allowed | - |
| `bno055_conditioner` | `/bno055/imu_sim`, `/bno055/mag_sim` (Gazebo IMU sensor) | Allowed: the simulated sensor plus its error model | - |
| `lidar_self_filter` | `/lidar/points_raw` (Gazebo LiDAR sensor) | Allowed: the simulated sensor | - |
| `robot_state_publisher` | `/joint_states` (Gazebo wheel/steering joints) | Allowed: only wheel/steer frames below `base_link`; nothing in navigation uses them | - |
| `map_server` -> global costmap static layer | arena rectangle from the **world file** (`world.yaml` `arena`) | **Cheating** (map built from the world file; border only, no obstacles) | Yes: `config/planning_area.yaml` (operator geofence in the map frame); `arena` removed from all world files |
| `controller_server`, `bt_navigator` | `odom_topic` = `/ground_truth/odom` by default | **Cheating** (default) | Yes: `/odometry/filtered` |
| `planner_server` | costmap, TF | Allowed | - |
| `local_costmap`, `global_costmap` | `/lidar/points`, `/map` (planning area), TF | Allowed after the map fix | Yes (map) |
| `truck_cmd_gate` (safety gate) | `/nav/cmd_vel`, `/lidar/points`, odom (default param `/ground_truth/odom`, launch set it per mode) | **Cheating** (default mode) | Yes: `/odometry/filtered` default and launch value |
| `truck_click_goal` (new) | gz click/stop, `/global_costmap/costmap`, TF map -> base_link, start pose from `truck.yaml` | Allowed (no world file, no ground truth) | New |
| `ros_gz_bridge` `/wheel/odom` | Gazebo Ackermann odometry | Unused, but sim-only odometry available on ROS | Yes: no longer bridged |
| `pose_error`, `mission` | `/ground_truth/odom`, world file (clearance scoring) | Allowed: measurement only, they publish nothing navigation reads (`mission` sends the goals and arms) | - |

Automated checks: `test/test_no_cheating.py` (static: configs, launch defaults, node sources, map
source, bridge) and `ros2 run truck_sim check_no_cheat` (live graph: forbidden subscriptions,
`/tf` publishers, required nodes). Live check on the default launch: **PASS**, `/tf` published
only by `ekf_filter_node` and `robot_state_publisher`. (Its first run gave a false FAIL on the
static TF publisher's random name suffix; fixed.) Unit tests: 40 passed.

### Quick check: sensors only, one 2 m goal: **FAIL**

`ros2 run truck_sim mission '[[2.0, 0.0, 0.0]]' --arm --estimate-topic /odometry/filtered` with
`pose_error` recording, default world:

| | Result |
|---|---|
| Nav2 | ABORTED after 23.8 s (planner "exceeded maximum iterations" once, then progress checker) |
| Truck (true pose) | drove 6.07 m to (5.34, -2.80), out of the planning area; closest to goal 0.78 m; no collision (min gap 0.118 m, cone_low) |
| `pose_error` | mean 3.51 m, max 6.01 m, final 6.01 m (98.9 % of distance); heading mean 0.84 deg, max 2.47 deg |

Cause found: `/lidar_odom` (KISS-ICP) stayed at about (0.06, 0.02) m the whole time, so the EKF
had no translation; the BNO055 heading was fine. Suspected but **not verified**: the floor
dominates the cloud and constrains only z/roll/pitch. Not fixed here (localization tuning was
outside this task). **So no sensors-only navigation works yet**; earlier PASS results used the
true pose.

### Click to navigate

Built: Gazebo GUI plugin `nav2_ws/truck_click_goal/` (Truck navigation panel: toggle, Stop truck,
status), bridge node `click_goal` (started by the navigation launch), `truck_click_viewer.sh`.

Checked (simulation running; clicks injected by publishing the plugin's Gazebo-transport
message, because I could not click the GUI myself):
- outside the area (10, 0): "Rejected ...: outside the planning area."
- on box_long (1.9, 0.15): "Rejected ...: too close to an obstacle seen by the LiDAR."
- about 2 m ahead (2.0, 0.8): accepted, armed, "Driving to ..."; it did **not** arrive
  (distance to go stuck near 2.2-2.4 m, the localization problem above).
- a new click replaced the goal; Stop cancelled and the gate reported disarmed.
- a later goal ended "FAILED ...: aborted by Nav2 (error code 0). Truck disarmed."
- the viewer built the plugin and Gazebo loaded the "Truck navigation" panel without errors.

Not checked: a real mouse click in the window (ray projection, drag vs click), and the status
line appearing in the panel.

---

Status on 2026-11-11 (older notes below; the Phase A results used the simulator's true pose). Phases A-C are **built and launch without errors**, but on your
instruction the navigation testing stopped partway through Phase A. Nothing in Phase B or C has
been driven. Nothing here is committed yet.

## Phase A: Nav2 with ground-truth localization (built; partly tested)

Built: ground-truth TF `map -> odom -> base_link`; bounded free-space arena map; 3D VoxelLayer
costmaps (marking band 0.04-0.6 m, ray-based clearing only where the LiDAR looks); Smac Hybrid-A*
(DUBIN, R_min 0.40 m); Regulated Pure Pursuit at 0.3 m/s; arming gate (`cmd_gate`, from the
boat); `waypoints` and scored `mission` commands; RViz config `navigation.rviz`.

Tests that were run (ground truth, before testing was stopped), scored from the simulator's true pose:

| Test | Result | Numbers |
|---|---|---|
| A1: goal (2, 0) in open space (`obstacles:=false`) | **PASS** | 9.3 s, 1.87 m driven, top speed 0.30 m/s, stopped 0.134 m short (tolerance 0.15) |
| A2: goal (2.4, 0) behind a 0.3 m box at (1.2, 0) | **PASS: went around** | 11.7 s, passed on the left; beside the box the truck stayed >= 0.322 m off the centre line (0.226 m needed); closest gap 0.139 m; no collision |
| A3: 3 waypoints (1.3, 0.1) (2.5, -0.15) (3.9, 0) in the course | **FAIL** | Waypoint 1 reached (0.011 m). Waypoint 2 aborted after 11.8 s: `RegulatedPurePursuitController detected collision ahead!` at (1.43, 0.06), heading -21 deg, 0.111 m from box_long. No real collision. |

A3 analysis (not verified): RPP's collision check projects the commanded arc forward
(`max_allowed_time_to_collision_up_to_carrot: 1.0` s). Leaving waypoint 1 with a -21 deg heading
toward box_long, that arc probably meets box_long's inflation. Candidates to try:
- lower `max_allowed_time_to_collision_up_to_carrot`
- raise Smac `cost_penalty` to keep paths further from obstacles
- a larger `yaw_goal_tolerance` or an intermediate heading at waypoint 1
- add a recovery behaviour (the behaviour tree, copied from the boat, has none)

Also checked: in an empty world, no phantom obstacles (local costmap 0 lethal cells; global costmap
only the 356 border cells); arming refused until inputs are fresh.

## Phase B: Sensor-based localization (built; launch-checked only, NOT driven)

- LiDAR odometry choice: **KISS-ICP**. It uses the full 3D cloud with no field-of-view
  assumption, so it fits a forward-only solid-state LiDAR, and the floor pins height and tilt.
  pointcloud_to_laserscan + slam_toolbox was rejected:
  - a 140 deg 2D slice of six small obstacles gives scan matching too little
  - slam_toolbox needs odometry rather than providing it
  - pointcloud_to_laserscan needs sudo

  rtabmap is not installed. KISS-ICP is **not in apt**, so it was installed with pip into the
  git-ignored `nav2_ws/.deps/truck_python` (`--no-deps`, so system numpy 1.26.4 stays in use).
  A synthetic check recovered a known 5 cm / 2 cm shift exactly.
- EKF (robot_localization): KISS-ICP x, y + BNO055 yaw and yaw rate; `map -> odom` static
  identity. Wheel odometry is not fused (the real truck has no encoders).
- BNO055 error model: gyro offset + bias drift, heading offset + wander, magnetometer hard-iron
  offset, covariances filled in.
- `localization:=ground_truth|sensors`; ground truth only on `/ground_truth/odom` in sensors mode.
- `pose_error` script (estimate vs ground truth, aligned at the start).

Launch check (no driving): no errors; `/lidar_odom` 9.6 Hz, `/odometry/filtered` 20 Hz (configured
30 Hz), `/bno055/imu` 94-98 Hz; TF `map -> odom -> base_link` with the EKF as the `odom` parent of
`base_link`; arming accepted on the EKF pose. **Not done:** loop drift numbers, Phase A tests with
`localization:=sensors`, the featureless test (`world_featureless.yaml` provided).

## Phase C: Tuning and repeatability (tooling built; NOT run, NOT tuned)

- `config/mission_course.yaml`: 5 weaving waypoints, never driven (waypoint 2 is the one A3
  failed on).
- `nav2_ws/truck_repeat_mission.sh N`: fresh headless simulation per run; reports success rate,
  time, closest approach, collisions, worst waypoint miss, localization error. Syntax-checked only.
- `nav2.yaml`, `ekf.yaml` and `kiss_icp.yaml` hold commented **starting** values; nothing was tuned.
  No before/after numbers exist.

## Unit tests

`cd nav2_ws/src/truck_sim && python3 -m pytest test`: 30 passed on 2026-11-11, 40 on 2026-11-16. They cover the gate logic,
geometry and clearance, the map file, the sensor models, the KISS-ICP frame maths and the config tools.
