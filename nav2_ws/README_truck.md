# RC truck simulation (manual driving, LiDAR, Nav2, sensor localization)

A Gazebo Harmonic / ROS 2 Jazzy model of our WPL D12 1:16 pickup with the Seyond Hummingbird
D1R on its cab roof and a BNO055 IMU, for testing LiDAR processing and navigation before moving
them to the boat. It follows the boat's layout: one headless server terminal, a separate Gazebo
window on the Intel GPU, an arming gate, and the same LiDAR contract (`/lidar/points`,
`sensor_msgs/PointCloud2`, `lidar_link`, best-effort sensor-data QoS). Simulation only.

> **Test status (2026-11-18).** Navigation uses **only the LiDAR and the BNO055** (see "How we
> avoid cheating"). In the walled room world (`world_room.yaml`, the navigation default), the
> same 8 click goals were run twice with the current setup: 15 of the 15 goals the truck set off
> for were reached (one more click came too early and the safety gate correctly refused to arm).
> The truck reverses only when it has to: 0 reverse moves in one run, one 15 cm back-out in the
> other. Localization error: max 0.08 m (`pose_error`, VGICP LiDAR odometry + BNO055). It stops
> 0.1-0.16 m from each click (goal tolerance). Two runs is not a repeatability study.
> **Moving obstacles** (2026-11-18, one run each, see "Moving obstacles"): a box appearing
> 0.35 m ahead, or walking across the path at 0.4 or 1.2 m/s, is stopped for (the truck is
> standing still when a 1.2 m/s walker aimed at it arrives) and the goal is still reached.
> Nothing behind the truck is seen. In the open
> `world.yaml` the forward-only LiDAR often sees only floor; the truck then stops
> (`lidar_odometry_lost`) instead of driving blind. See `TRUCK_PROGRESS.md` (repository root).

Package: `nav2_ws/src/truck_sim`. Scripts in `nav2_ws/`: `truck_env.sh`, `truck_run.sh` (manual
driving), `truck_nav_run.sh` (with Nav2), `truck_gui.sh`, `truck_click_viewer.sh` (Gazebo window
with the click-to-navigate panel), `truck_repeat_mission.sh`.
VRX is not needed. **Never run the truck and the boat at the same time**, or two truck
simulations: they publish the same `/clock`, `/tf` and `/lidar/points`. Check first with
`pgrep -af "gz sim"`.

## Build (once, and after adding files)

```bash
cd ~/mtr-lidar-starter
source nav2_ws/truck_env.sh
(cd nav2_ws && colcon build --base-paths src --symlink-install --packages-select truck_sim)
source nav2_ws/truck_env.sh   # again, so the new package is found
```

With `--symlink-install`, edits to configs, xacro, launch, RViz or Python files only need a
restart. Unit tests (no simulation needed): `source nav2_ws/truck_env.sh`, then
`cd nav2_ws/src/truck_sim && python3 -m pytest test`. Real truck: [README_real_truck.md](README_real_truck.md).

### Install small_gicp (required: the default localization uses it)

The LiDAR odometry uses small_gicp (VGICP); it is not packaged in apt for Jazzy. Install it into
a git-ignored folder, which leaves the system Python untouched (`--no-deps` keeps the system
numpy that ROS uses):

```bash
cd ~/mtr-lidar-starter
python3 -m pip install --target nav2_ws/.deps/truck_python --no-deps small_gicp==1.0.1
```

Optional, only for the comparison backend `backend: kiss` in `config/lidar_odometry.yaml`:

```bash
python3 -m pip install --target nav2_ws/.deps/truck_python --no-deps kiss-icp==1.3.0 \
  "pydantic>=2" pydantic-core annotated-types typing-inspection typing-extensions \
  pydantic-settings python-dotenv pyquaternion natsort tqdm typer click shellingham
```

`truck_env.sh` adds that folder to `PYTHONPATH`. To undo: `rm -rf nav2_ws/.deps/truck_python`.

## A. Manual driving (tested)

| Terminal | Paste | Wait for / do |
|---|---|---|
| 1. Simulation | `cd ~/mtr-lidar-starter && bash nav2_ws/truck_run.sh` | A line ending in `self-hits removed, ... published` (about 10 s) |
| 2. Gazebo window | `cd ~/mtr-lidar-starter && bash nav2_ws/truck_gui.sh` | The truck among the cones and boxes |
| 3. Driving | `cd ~/mtr-lidar-starter && source nav2_ws/truck_env.sh && ros2 run teleop_twist_keyboard teleop_twist_keyboard` | Click this terminal, press `i` to drive, `k` to stop |
| 4. RViz | `cd ~/mtr-lidar-starter && source nav2_ws/truck_env.sh && GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA rviz2 -d nav2_ws/src/truck_sim/rviz/truck.rviz --ros-args -p use_sim_time:=true` | Coloured LiDAR points ahead of the truck |

To stop: press `k` in the teleop terminal, close the Gazebo and RViz windows, then Ctrl+C
Terminal 1. A final `gz ... process has died [... exit code -11]` during shutdown is Gazebo's
rendering teardown and can be ignored.

Teleop keys: `i` forward, `,` reverse, `u`/`o` forward-left/right, `m`/`.` reverse while
steering, `j`/`l` steer without moving, **`k` stop**. The truck keeps the last command until you
press another key. Speed is capped at 1.0 m/s in manual driving. The tightest turn is a 0.38 m
radius, so a turn rate above speed / 0.38 makes no difference.

`truck_run.sh` (and `truck_nav_run.sh`) options, combine freely:

| Option | Effect |
|---|---|
| `reverse:=false` | (`truck_nav_run.sh` only) Never reverse: the planner, both controllers and the gate refuse it. Default `true`: forward driving is planned first; reversing (up to 0.15 m/s, blind, see Known limits) is used only when no forward path exists or the truck is stuck |
| `localization:=ground_truth` | **Cheating baseline**: drive on the simulator's true pose instead of LiDAR odometry + BNO055 (default `sensors`). Comparison only; `check_no_cheat` fails in this mode |
| `lidar_full_res:=false` | 128 x 96 LiDAR samples, a quarter of the rays. Default `true`: 256 x 192, the real D1R resolution (0.55 x 0.52 deg, 10 Hz) |
| `payload_mass:=0.8` | Total payload in kg, **including** the 0.22 kg LiDAR |
| `lidar_pitch_deg:=10` | Tilt the LiDAR down 10 degrees (negative = up) |
| `lidar_imu:=false` | Disable the D1R's built-in IMU (`/lidar/imu`) |
| `obstacles:=false` | Empty ground plane |
| `world_config:=/path/world.yaml` | Another obstacle course (see `config/world_*.yaml`) |
| `rviz:=true` | Also open RViz from this terminal |
| `config:=/path/truck.yaml` | Another truck config |

## B. Navigation with Nav2 (sensors only; lightly tested)

| Terminal | Paste | Wait for / do |
|---|---|---|
| 1. Simulation + Nav2 | `cd ~/mtr-lidar-starter && bash nav2_ws/truck_nav_run.sh` | `Managed nodes are active` (about 10 s). Starts the walled room world |
| 2. Gazebo window (optional) | `cd ~/mtr-lidar-starter && bash nav2_ws/truck_click_viewer.sh` | The truck and the Truck navigation panel (see E) |
| 3. RViz | `cd ~/mtr-lidar-starter && source nav2_ws/truck_env.sh && GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA rviz2 -d nav2_ws/src/truck_sim/rviz/navigation.rviz --ros-args -p use_sim_time:=true` | Map, costmaps, truck |
| 4. Commands | `cd ~/mtr-lidar-starter && source nav2_ws/truck_env.sh` | then the commands below |

The truck starts **DISARMED**. In Terminal 4, arm it, then send goals:

```bash
ros2 service call /nav/arm std_srvs/srv/SetBool '{data: true}'   # expect success=True, 'armed'
ros2 run truck_sim waypoints '[[2.0, 0.0, 0.0]]'                  # one goal: x, y metres, yaw radians
ros2 run truck_sim waypoints '[[1.3, 0.1, 0.0], [2.5, -0.15, 0.0], [3.9, 0.0, 0.0]]'
ros2 service call /nav/arm std_srvs/srv/SetBool '{data: false}'  # disarm when done
```

Or use **Nav2 Goal** in the RViz toolbar (click, drag for heading), or click in Gazebo (E).
Coordinates are the `map` frame = the truck's start pose: (0, 0) facing +X; +Y is left. With the
default spawn this equals the Gazebo world frame. Goals must be inside the planning area
(`config/planning_area.yaml`: x -2 to 6, y -2.5 to 2.5 m). `status=4 ... error_code=0` means success. Ctrl+C on `waypoints`
cancels. Arming fails with `waiting for three fresh clouds...` for the first few seconds;
retry.

**Scored runs.** `mission` sends the same goals and scores them against ground truth: time, how
close it got to each waypoint, the smallest truck-to-obstacle gap (0 = collision) and, with
`--estimate-topic`, the localization error. It arms first with `--arm` and disarms at the end:

```bash
ros2 run truck_sim mission '[[2.0, 0.0, 0.0]]' --arm
ros2 run truck_sim mission --file install/truck_sim/share/truck_sim/config/mission_course.yaml --arm
```

Run these from `nav2_ws/` for the `--file` path, or give the full path.

**Avoidance test world** (one box on the straight line to the goal):

```bash
# Terminal 1
bash nav2_ws/truck_nav_run.sh world_config:=$HOME/mtr-lidar-starter/nav2_ws/src/truck_sim/config/world_box_test.yaml
# Terminal 4
ros2 run truck_sim mission '[[2.4, 0.0, 0.0]]' --arm \
  --world-config ~/mtr-lidar-starter/nav2_ws/src/truck_sim/config/world_box_test.yaml
```

Check `max_abs_y_m` (it must leave the centre line by more than 0.226 m to clear the box) and
`min_clearance_m` in the output.

### How navigation is set up

- **Localization:** LiDAR odometry (VGICP) + BNO055 in an EKF, see C. `map -> odom` is a
  static identity. (`localization:=ground_truth` is the cheating comparison baseline.)
- **Map:** a bounded free-space map (chosen over a rolling window because it is simpler and gives
  a fixed planning area): the operator's planning area from `config/planning_area.yaml`, with an
  occupied border and no obstacles. It is **not** read from the world file. Obstacles come only
  from the LiDAR.
- **Costmaps:** obstacle layers on `/lidar/points`. Marking uses returns 0.04-0.6 m above the
  floor (floor noise near the truck reaches 2.7 cm). Clearing uses rays, including rays to the
  floor, so free space is cleared only where the forward-only D1R actually looks. Obstacles
  behind or beside the truck are never cleared. The **global** (planning) costmap is a 3D
  VoxelLayer: a ray passing *over* a low box does not erase it. The **local** costmap (3 x 3 m
  rolling, used for the controller's and BackUp's collision checks) is a 2D ObstacleLayer: each
  update clears along rays, then re-marks the same scan's returns, so anything still in view stays
  marked. It is 2D because in 3D a box that crossed in front left its whole track marked above
  LiDAR height, where no ray could clear it (the truck then refused to drive on). Local: 5 cm cells. Global costmap: the planning area, 5 cm cells. Inflation
  radius 0.30 m (just over the footprint's 0.24 m circumscribed radius), cost scaling 10.
- **Planner:** Smac Hybrid-A*, two instances. `GridBased` (DUBIN, forward only) is always tried
  first. `GridBasedReverse` (REEDS_SHEPP, reverse costs 3x) is used only when no forward path
  exists, or to back out after the controller got stuck (see Replanning). Reeds-Shepp search on
  every plan added 5-10 cm reverse jogs at the start of ordinary paths, and a higher reverse cost
  (tried up to 30x) did not remove them. Minimum turning radius 0.40 m. The geometric
  radius is L / tan(30 deg) = 0.19 / 0.577 = 0.33 m, but Gazebo's AckermannSteering clamps
  commands to L / sin(30 deg) = 0.38 m, plus 5 % margin.
- **Controller:** Regulated Pure Pursuit, 0.3 m/s, no rotate-in-place, two instances:
  `FollowPath` never reverses and follows forward paths; `FollowPathReverse`
  (`allow_reversing`) follows only paths from `GridBasedReverse`. With reversing allowed on
  every path, RPP backed up whenever its lookahead point fell behind the truck (after replans,
  near goals): 11 small reverse moves in one run on paths with no reverse in them. Lookahead
  0.25-0.5 m (was 0.35-0.8): a longer one cut corners into obstacles and aborted with
  "collision ahead". MPPI (Ackermann model) was tried and rejected: untuned, it drifted into a
  cone on the first goal.
- **Replanning** (`behavior_trees/to_pose.xml`): every 3 s from the current pose, or at once when
  the goal changes or the path is blocked, forward first, then with reversing. The behaviour tree
  remembers which planner made the path and picks the matching controller. If following fails
  (e.g. "collision ahead" when something appeared close in front), it recovers up to 5 times:
  wait 2 s, back up 0.25 m at 0.1 m/s (Nav2 `behavior_server` BackUp, through the gate; with
  `reverse:=false` the gate refuses and it just times out), then replan forward first. No
  costmap is cleared: clearing the local one (tried) also erased the memory of the free floor
  behind the truck, which the LiDAR never sees again, so every later BackUp refused and the truck
  stayed stuck. The global costmap is never cleared either.
- **Safety gate** (`cmd_gate`, adapted from the boat's thrust adapter): Nav2 publishes
  `/nav/cmd_vel`; only the gate drives `/cmd_vel`. It starts disarmed, and `/nav/arm` needs fresh
  pose and LiDAR plus three good clouds and one second of stable inputs. Stale pose (0.5 s),
  LiDAR (1.0 s) or LiDAR odometry not tracking (1.0 s, `lidar_odometry_lost`) **latches disarmed**.
  Reverse is capped at 0.15 m/s (refused with `reverse:=false`); the LiDAR obstacle stop only
  covers forward motion, because the D1R cannot see behind. Command loss (0.5 s) or a real return inside the footprint
  swept over the stopping distance stops the truck. So does an **approaching obstacle**:
  consecutive scans are compared in 16 directions around the footprint, with the truck's own
  motion (EKF odometry) removed, and the truck stops for 1 s if something within 1 m closes in
  faster than 0.4 m/s with under 1 s to contact (2 scans in a row; `approach_*` in `nav2.yaml`).
  Scan pairs where the truck's own odometry jumped (over 0.6 m/s or 3 rad/s) or the closing speed
  is implausible (over 4 m/s) are ignored.
  Static obstacles never trigger it (0 stops in the 8-click test); obstacles coming into view at
  the edge of the 140 deg field of view are ignored, not mistaken for approaching. It caps speed at 0.3 m/s and limits curvature
  to 1 / 0.40 m. Status: `ros2 topic echo /nav/safety_status`. While disarmed the gate is silent,
  so keyboard teleop still works. **Do not teleop while armed**: both would drive `/cmd_vel`.
- All values are in `config/nav2.yaml` (Nav2 + gate), with comments.

## C. Sensor-based localization (the default)

Used by default by `truck_nav_run.sh` and `truck_run.sh`.

- **Floor removal.** Points less than `min_height` (0.04 m) above the ground in `base_link` are
  dropped before registration. The flat floor was 98 % of each scan and held ICP's x/y at zero
  (KISS-ICP reported 0.00 m after a 2.8 m drive).
- **Blind scans.** With fewer than `min_points` (20) points above the floor, x/y cannot be
  measured. `lidar_odometry` then holds its last pose (so the EKF does not extrapolate; it once
  drifted to 634 m) and publishes `/lidar_odom/tracking: false`. If tracking is false for 1 s,
  the gate latches DISARMED with reason `lidar_odometry_lost`, and arming is refused until the
  LiDAR sees something again. Coasting through blind scans was tried offline and rejected:
  without wheel encoders the speed is unknown when the truck slows or stops.
- **Walls.** A forward-only LiDAR in an open plane with six small objects is blind whenever it
  turns away from them. The navigation default is therefore `world_room.yaml` (the same course
  inside four 0.5 m walls, like an indoor room).

- **LiDAR odometry: VGICP (small_gicp).** Each 3D scan is registered against a local voxel map
  of earlier scans, with no field-of-view assumption, so it suits a forward-only solid-state
  LiDAR. GICP matches each point to the local surface *shape*, not to the nearest single point.
  That matters along walls: with KISS-ICP (point to point, used until 2026-11-17) the LiDAR hits
  on a wall slide along with the truck, the wall "looks unchanged", and up to 35 % of the travel
  was lost (errors up to 0.39 m, which broke 3-point turns). On the same recorded room drives
  VGICP had 2-3 mm mean error vs 127-132 mm, at about 2 ms per scan.
- **Facing a single wall** (degeneracy): with only one flat wall in view, motion along that wall
  cannot be measured. GICP's Hessian shows it (weakest/strongest translation eigenvalue ~0.01,
  vs 0.5-0.96 normally); without handling, it once slid 2.4 m along a wall in about 1 s. Now,
  below a ratio of 0.1 the step along the weak direction comes from the motion prediction
  (previous step, decayed 0.8 per scan) instead of GICP, and every step is capped at 0.06 m per
  scan (0.6 m/s, twice the top speed). Replaying that recording: max error 0.063 m instead of
  2.9 m. Settings `gicp.degenerate_ratio`, `gicp.degenerate_decay`, `gicp.max_step`.
  Node: `lidar_odometry` -> `/lidar_odom` (no TF). Settings: `config/lidar_odometry.yaml`
  (`backend: kiss` switches back to KISS-ICP for comparison).
  Rejected earlier: `pointcloud_to_laserscan` + slam_toolbox (a 140 deg 2D slice of a sparse
  course gives scan matching little to work with, slam_toolbox needs odometry as input, and
  `pointcloud_to_laserscan` needs `sudo apt install`); rtabmap ICP odometry (not installed, heavy).
- **Fusion:** robot_localization EKF (`config/ekf.yaml`) fuses LiDAR odometry x, y with the BNO055's
  heading and yaw rate. It publishes `odom -> base_link` and `/odometry/filtered`.
  `map -> odom` is a static identity (no SLAM). Wheel odometry is not fused, because the real
  truck has no wheel encoders.
- **BNO055 errors** (`bno055_conditioner`, values in `truck.yaml`): gyro zero-rate offset (0.3
  deg/s std, per run) plus slow bias drift; fused-heading error (1 deg offset + 1.5 deg slow
  wander + 0.2 deg white); magnetometer hard-iron offset and noise; covariances filled in.
- **Ground truth** is only for measuring, on `/ground_truth/odom` (see "How we avoid cheating").
- **Measure the error** while driving (teleop or Nav2), Ctrl+C to finish:

  ```bash
  ros2 run truck_sim pose_error                     # /odometry/filtered vs /ground_truth/odom
  ros2 run truck_sim pose_error --estimate /lidar_odom   # LiDAR odometry alone
  ```

  It reports the mean, max and final position error, the final error as a % of the distance
  driven, and the heading error.
- **Featureless test:** `world_config:=.../config/world_featureless.yaml` (an empty floor). Expect
  `lidar_odometry_lost` immediately: there is nothing to localize against.

## D. Repeated missions

```bash
bash nav2_ws/truck_repeat_mission.sh 5                    # course, sensors localization, 5 runs
LOCALIZATION=ground_truth bash nav2_ws/truck_repeat_mission.sh 5   # cheating baseline, comparison only
bash nav2_ws/truck_repeat_mission.sh 3 '[[2.0, 0.0, 0.0]]'
```

Each run starts a fresh headless simulation, arms, runs `mission`, and stops it. It prints a table
(success, time, closest approach, collision, worst waypoint miss, localization error).
Results go to `nav2_ws/truck_results/<time>/`. The course is `config/mission_course.yaml`
(5 waypoints, **never driven yet**). Stop any other simulation first; the script refuses to start
if one is running.

## E. Click to navigate in Gazebo

The **Truck navigation** panel in the Gazebo window sends floor clicks to Nav2 (adapted from the
boat's version). The bridge node (`click_goal`) starts automatically with `truck_nav_run.sh`
(`click_goal:=false` turns it off).

| Terminal | Paste | Wait for / do |
|---|---|---|
| 1. Simulation + Nav2 | `cd ~/mtr-lidar-starter && bash nav2_ws/truck_nav_run.sh` | `Managed nodes are active` |
| 2. Gazebo window | `cd ~/mtr-lidar-starter && bash nav2_ws/truck_click_viewer.sh` | Builds the plugin (first time ~30 s), opens the window on the Intel GPU. Smoother: `TRUCK_GUI_GPU=NVIDIA bash nav2_ws/truck_click_viewer.sh` (ran without crashing on 2026-11-18; Intel stays the default because the boat's GUI used to crash on NVIDIA) |

1. In the **Truck navigation** panel (right-hand dock; scroll the dock if hidden), switch on
   **Click to navigate**. No arming command is needed: each click arms.
2. Left-click the floor. Dragging still moves the camera; only a click without movement counts.
3. Read the status line: the destination, `Driving to ... m to go`, then `SUCCESS` or
   `FAILED ... (why)`. Rejected clicks say why. Arrival and failure disarm the truck.
4. A new click cancels the current goal and replaces it. **Stop truck** cancels and disarms.

Arrival heading: a click has no heading, and a car-like truck may need a loop or a 3-point turn
to arrive at an arbitrary one. The bridge asks the Nav2 planner (Hybrid-A*, planning only) for
paths at 8-9 arrival headings: the shortest forward-only (Dubins) heading whose footprint fits at
the goal, plus every 45 deg. It sends the goal whose path is cheapest, counting reverse metres
double. Forward-only paths are tried first; headings are planned with reversing allowed only if
none has a forward path. A click with no path at any heading is rejected ("no path found from here").

How it works: the plugin intersects the camera ray with the ground plane z = 0 and publishes the
world point. The bridge converts it to `map` with the start pose from `truck.yaml` (`spawn`),
the same convention localization uses. It rejects clicks outside the global costmap (the planning
area), on unknown cells, or with a lethal/inscribed cell within 0.08 m in Nav2's **LiDAR global
costmap** (`/global_costmap/costmap`). It never reads the world file. Its truck pose for the goal
heading comes from TF `map -> base_link` (the EKF). An obstacle the LiDAR has not seen yet is not
rejected; Nav2 then plans around it once seen, or fails. If the LiDAR sees only floor, arming is refused
(`lidar_odometry_lost`) and the panel says so.
Do not send waypoint, mission or RViz goals at the same time as click goals.

Build needs: `ros-jazzy-gz-gui-vendor`, `ros-jazzy-gz-rendering-vendor`,
`ros-jazzy-gz-transport-vendor`, `qtdeclarative5-dev`, `cmake`, `g++`. Plugin source:
`nav2_ws/truck_click_goal/` (build log in its `build/build.log`).

## How we avoid cheating

The real truck has only the D1R LiDAR (`/lidar/points`) and the BNO055 (`/bno055/imu`): no GNSS
(indoors), no wheel encoders. The simulator's knowledge must never reach localization, Nav2, the
costmaps, the click bridge or the safety gate.

| Simulator-only data | Status |
|---|---|
| True pose `/ground_truth/odom` | Bridged for **measurement only** (`pose_error`, `mission` scores). No navigation node subscribes. |
| Ground-truth TF (`ground_truth_localization`) | Not started by default; only with `localization:=ground_truth` (labelled cheating). |
| Gazebo wheel odometry (`/truck/odometry`) | Not bridged at all (there is no `/wheel/odom` or `/odom`). |
| Gazebo TF (`/truck/tf`) | Not bridged. |
| Obstacle positions / world file | Used only to build the Gazebo world and by `mission` for clearance scoring. The navigation map comes from `planning_area.yaml`. |
| Click positions | The user's input, converted with the declared start pose; obstacles checked in the LiDAR costmap. |

Sensors are simulated from Gazebo (that is their job): the LiDAR with range noise and a
self-filter, the BNO055 with the error model in `bno055_conditioner`.

Checks:

```bash
cd nav2_ws/src/truck_sim && python3 -m pytest test/test_no_cheating.py   # static: configs, launch defaults, node sources
ros2 run truck_sim check_no_cheat                                        # live: while truck_nav_run.sh runs
```

`check_no_cheat` inspects the running ROS graph. It fails if any node except the measurement
tools (`pose_error`, `truck_mission`) and the bridge subscribes to a ground-truth, Gazebo pose,
`/odom` or `/wheel/odom` topic, if anything except the EKF and `robot_state_publisher` publishes
`/tf` (static TF publishers allowed on `/tf_static`), or if a required sensor-only node is missing.

## Interfaces

| Topic | Type | Frame | Rate |
|---|---|---|---|
| `/cmd_vel` (truck input) | `geometry_msgs/Twist`: linear.x m/s, angular.z rad/s | | |
| `/nav/cmd_vel` | Nav2 output, into the gate | | 10 Hz |
| `/nav/arm` (service), `/nav/safety_status` | `std_srvs/SetBool`, JSON string | | 20 Hz |
| `/lidar/points` | `PointCloud2`, self-filtered, best effort | `lidar_link` | 10 Hz |
| `/lidar/points_raw` | `PointCloud2`, straight from Gazebo, best effort | `lidar_link` | 10 Hz |
| `/bno055/imu` | `Imu`, with orientation and covariances, BNO055 error model | `bno055` | 100 Hz |
| `/bno055/mag` | `MagneticField`, tesla, with hard-iron offset | `bno055` | 100 Hz |
| `/lidar/imu` | `Imu` from the D1R's integrated IMU (optional) | `lidar_imu` | 100 Hz |
| `/ground_truth/odom` | `Odometry`, true pose (simulation only) | `map` -> `base_link` | 50 Hz |
| `/lidar_odom` | `Odometry`, VGICP LiDAR odometry (holds the last pose while blind) | `odom` -> `base_link` | 10 Hz |
| `/lidar_odom/tracking` | `std_msgs/Bool`: false when only floor is in view | | 10 Hz |
| `/odometry/filtered` | `Odometry`, EKF; the pose Nav2 and the gate use | `odom` -> `base_link` | ~20 Hz |
| gz `/truck_nav/click_goal/{world,stop,status}` | Gazebo transport: `Vector3d` click, `Boolean` stop, `StringMsg` status | world | |
| `/tf`, `/tf_static` | map -> odom -> base_link -> wheels, bno055, lidar_link -> lidar_imu | | |

`base_link` is on the ground directly below the centre of the rear axle (+X forward, +Y left,
+Z up). `lidar_link` is the optical centre, 0.1235 m above the ground. `bno055` is on the chassis
deck at (0.095, 0, 0.057). Both IMUs report ENU orientation (yaw 0 = spawn heading) and
acceleration including gravity. The BNO055 topic and frame names default to those of the common
ROS 2 `bno055` driver; set `bno055.imu_topic`, `mag_topic` and `frame_id` to match ours.
`/lidar/points` contains only real returns and is unorganised.

## Configuration files (`nav2_ws/src/truck_sim/config/`)

| File | Contents |
|---|---|
| `truck.yaml` | Every dimension, mass, mount, limit; LiDAR; BNO055 and its error model; self-filter |
| `world.yaml` | Obstacle course, open floor (simulator only; navigation never reads it). Default for manual driving |
| `world_room.yaml` | The same course inside four walls. Default for `truck_nav_run.sh` |
| `planning_area.yaml` | Planning area / geofence for the navigation map, in the map frame |
| `world_box_test.yaml`, `world_featureless.yaml` | Avoidance and featureless test worlds |
| `nav2.yaml` | Planner, controller, costmaps, safety gate (untuned starting values) |
| `ekf.yaml`, `lidar_odometry.yaml` | Sensor localization (light tuning, see C) |
| `mission_course.yaml` | 5-waypoint weaving course |

Self-filter: points inside a box around the truck (in `base_link`, so a tilted LiDAR is handled)
are removed. The box is the body, the wheels at full lock and the LiDAR, plus `margin` and
3 x the range noise: x -0.067 to 0.257, y +/-0.128, z -0.04 to 0.182 m.

### Moving obstacles

Tested in `world_room.yaml` with a 0.3 x 0.3 x 0.5 m box that Gazebo moves (the truck only sees
it through the LiDAR; ground truth only measures the gap). Truck driving at 0.3 m/s down the free
y = 1.5 lane to (5.0, 1.5). (The test script was a development tool and is not in the repo.)

| Scenario | Before (2026-11-18 morning) | Now |
|---|---|---|
| Box appears 0.8 m ahead | reached, 0.34 m gap | reached, 0.29 m gap |
| Box appears 0.35 m ahead | gate stopped (0.24 m gap), then Nav2 gave up | stopped, waited, backed up, reached (0.16 m gap) |
| Box crosses 1.6 m ahead at 0.4 m/s | reached, 0.27 m gap | reached, 0.29 m gap |
| Box walks into the path at 1.2 m/s, aimed at the truck | **hit at full speed (0.3 m/s)** | truck stopped (0-0.05 m/s) when the box reached it; goal reached (5 runs over the day's versions) |
| Box 11 cm ahead of the truck's front corner, goal to the other side (found by hand testing) | stuck: BackUp refused after the first try, goal aborted | reached (0.15 m gap, 2 runs) |
| Box vanishes while the truck is beside it | old spot stays marked (15/25 cells) | still marked (10/25): routed around it |
| Static 8-click test | - | 8/8 in 4 runs; one false approach stop in 32 goals (cause not confirmed; plausibility guards added after) |

A box aimed at the truck still touches it: the truck can only stop, not dodge. What is not
handled: anything approaching from behind or beside outside the 140 deg view; ghosts in the
**global** costmap (a removed obstacle beside or behind the truck stays marked and can block a
narrow passage); faster than about 1.5 m/s (two scans to confirm, 0.1 s each).

## Troubleshooting

| Symptom | Likely cause and fix |
|---|---|
| `Package 'truck_sim' not found` | Build, then `source nav2_ws/truck_env.sh` in that terminal. |
| No points in RViz / `ros2 topic hz` silent | The simulation is not running, or the terminal skipped `source nav2_ws/truck_env.sh`. PointCloud2 displays must be Best Effort. |
| Times jump, odd point counts | Two simulations are running. Stop everything, check `pgrep -af "gz sim"`, `pkill -f "gz sim"` if needed. |
| `/nav/arm` says `waiting for three fresh clouds...` | Just started; wait a few seconds and retry. |
| `/nav/arm` says `stale_pose` / `stale_lidar`, or the truck disarms itself | An input stopped. `ros2 topic echo /nav/safety_status` shows details. Fix it, then arm again. |
| `lidar_odometry_lost` (panel: "arming refused") | The LiDAR sees only floor, so position is unknown. Use the room world, or drive it (teleop, disarmed) until obstacles or walls are in view. |
| Goal accepted but the truck does not move | Not armed, or the gate is stopping it: check `reason` in `/nav/safety_status` (`obstacle_stop`, `command_timeout`). |
| `RegulatedPurePursuitController detected collision ahead!` | The controller's arc to its lookahead point touches an obstacle. The navigator replans up to 3 times; it can still fail next to obstacles. |
| `failed to plan ... "Start occupied"` | The truck's footprint touches an inflated obstacle, so no plan can start. Forward-only: drive it out with teleop (disarmed), then click again. |
| Panel: "no path found from here" | No arrival heading has a path (truck boxed in, or the goal is too tight). Click a goal with more room, or teleop it out. |
| Truck "arrives" but is visibly off, or later goals fail oddly | Localization drifted (often along a single wall). Measure with `pose_error`; restart the simulation to reset. |
| `small_gicp is not importable` | Run the small_gicp install above (or `kiss_icp ...` with `backend: kiss`). |
| Truck does not move with teleop | Click the teleop terminal. If Nav2 is running and armed, disarm first. |

## Known limits

- **Moving obstacles** are detected, not tracked or predicted (see "Moving obstacles"). The truck
  stops for them but does not plan around where they are going, and sees nothing behind it.

- **Navigation is lightly tested and untuned** (see the status box at the top).
- **Reversing is blind.** The D1R cannot see behind, so reverse moves rely on what the costmap
  remembers from earlier views, and the gate's LiDAR stop only covers forward motion. Reverse is
  capped at 0.15 m/s and only used when needed; anything that moves in behind the truck will be
  hit. `reverse:=false` to never reverse (then a wedged truck stays stuck).
- **Open areas.** On recorded drives in the open `world.yaml` (few objects, no walls) VGICP was
  slightly *worse* than KISS-ICP (mean 0.55-0.70 m vs 0.39-0.68 m); both are poor there because the LiDAR often
  sees almost nothing. Navigation is only tested in the walled room.
- **Single-wall degeneracy** is handled by holding the predicted motion along the wall (see C),
  which is a guess: if the truck changes speed while facing only a wall, that error stays in the
  estimate. It is bounded by the step cap, not corrected later (there is no loop closure).
- **The forward-only LiDAR** never sees beside or behind the truck, so obstacles there are known
  only if seen earlier.
- **Drive is velocity-controlled.** AckermannSteering sets wheel speeds directly; motor torque and
  battery are not modelled. Payload mass changes weight transfer, grip and tipping, not
  straight-line acceleration.
- In manual mode (`truck_run.sh`) there is no command timeout: press `k` before closing teleop.
- The LiDAR is ideal apart from gaussian range noise: no beam divergence, no multi-return, no
  motion distortion, and anything closer than 0.1 m is invisible.
- The ground is perfectly flat with uniform grip. The magnetic field is Gazebo's default
  (48.6 µT), and heading 0 is world +X, not magnetic north.
- Sensor localization's `map` is the start pose, because `map -> odom` is identity and odometry
  starts at the spawn pose. Clicks in Gazebo are converted with the spawn pose in `truck.yaml`, so
  a different spawn must be set there (not only on the command line) for clicks to land right.
- Dimensions are the spec values; the wheels (0.152 m across) are wider than the 0.115 m body.
  Replace them with measurements of the real truck.
