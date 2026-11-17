# Truck simulation progress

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
