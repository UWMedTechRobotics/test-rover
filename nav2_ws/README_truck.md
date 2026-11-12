# RC truck simulation (step 1: manual driving + LiDAR)

A Gazebo Harmonic / ROS 2 Jazzy model of our WPL D12 1:16 pickup with the Seyond Hummingbird
D1R on its cab roof, for testing LiDAR processing and (later) navigation before moving them to
the boat. It follows the boat's layout: one headless server terminal, a separate Gazebo window on
the Intel GPU, and the same LiDAR contract (`/lidar/points`, `sensor_msgs/PointCloud2`,
`lidar_link`, best-effort sensor-data QoS). No Nav2 yet.

Package: `nav2_ws/src/truck_sim`. Scripts: `nav2_ws/truck_env.sh`, `truck_run.sh`, `truck_gui.sh`.
VRX is not needed. **Never run the truck and the boat at the same time**: both publish `/clock`,
`/tf` and `/lidar/points`. Check first with `pgrep -af "gz sim"`.

## Quick start

Open four Ubuntu/WSL terminals. The first time only, build (in any terminal):

```bash
cd ~/mtr-lidar-starter
source nav2_ws/truck_env.sh
(cd nav2_ws && colcon build --base-paths src --symlink-install --packages-select truck_sim)
```

Then, in order:

| Terminal | Paste | Wait for / do |
|---|---|---|
| 1. Simulation | `cd ~/mtr-lidar-starter && bash nav2_ws/truck_run.sh` | A line ending in `self-hits removed, ... published` (about 10 s) |
| 2. Gazebo window | `cd ~/mtr-lidar-starter && bash nav2_ws/truck_gui.sh` | The truck among the cones and boxes |
| 3. Driving | `cd ~/mtr-lidar-starter && source nav2_ws/truck_env.sh && ros2 run teleop_twist_keyboard teleop_twist_keyboard` | Click this terminal, press `i` to drive, `k` to stop |
| 4. RViz | the command in [Terminal 4](#terminal-4-lidar-in-rviz) below | Coloured LiDAR points ahead of the truck |

To stop: press `k` in the teleop terminal, close the Gazebo and RViz windows, then Ctrl+C
Terminal 1. Each section below explains one terminal in more detail.

## Check that it works

In any spare terminal, while Terminal 1 is running:

```bash
cd ~/mtr-lidar-starter && source nav2_ws/truck_env.sh
ros2 topic hz /lidar/points                      # about 10 Hz; Ctrl+C to stop
ros2 topic echo --once --field header /lidar/points   # frame_id: lidar_link
ros2 topic echo --once --field pose.pose.position /odom   # changes as you drive
```

Terminal 1 prints the self-filter statistics every 5 seconds. With the default 128 x 96 LiDAR
expect about 12288 rays, 6000 returns and 550 self-hits removed per cloud.

## Build (once, and after adding files)

```bash
cd ~/mtr-lidar-starter
source nav2_ws/truck_env.sh
cd nav2_ws && colcon build --base-paths src --symlink-install --packages-select truck_sim && cd ..
source nav2_ws/truck_env.sh   # again, so the new package is found
```

With `--symlink-install`, edits to the config, xacro, launch, RViz or Python files only need a
restart of Terminal 1. Unit tests: `cd nav2_ws/src/truck_sim && python3 -m pytest test`.

## Terminal 1: simulation (headless)

```bash
cd ~/mtr-lidar-starter
bash nav2_ws/truck_run.sh
```

Wait for a line like
`lidar_self_filter: 25 clouds; per cloud: 12288 rays, 6082 returns, 560 self-hits removed, ...`.
Ctrl+C stops everything. A final `gz ... process has died [... exit code -11]` during that
shutdown is Gazebo's rendering teardown and can be ignored.

Options (combine freely):

| Option | Effect |
|---|---|
| `lidar_full_res:=true` | 255 x 192 samples (real D1R resolution) instead of 128 x 96 |
| `payload_mass:=0.8` | Total payload in kg, **including** the 0.22 kg LiDAR |
| `lidar_pitch_deg:=10` | Tilt the LiDAR down 10 degrees (negative = up) |
| `lidar_imu:=false` | Disable the D1R's built-in IMU (`/lidar/imu`) |
| `obstacles:=false` | Empty ground plane |
| `rviz:=true` | Also open RViz from this terminal |
| `config:=/path/truck.yaml` | Use another truck config |

## Terminal 2: Gazebo window (optional)

```bash
cd ~/mtr-lidar-starter
bash nav2_ws/truck_gui.sh
```

This attaches to the running server and starts no physics. Like the boat's Terminal 4, it uses the
Intel GPU for the window only; the server keeps NVIDIA for the GPU LiDAR. The camera starts
behind the truck; right-click the truck and choose **Follow** to track it. If the window is
unstable, add `--render-engine ogre`.

## Terminal 3: drive with the keyboard

```bash
cd ~/mtr-lidar-starter
source nav2_ws/truck_env.sh
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Keep this terminal focused. `i` forward, `,` reverse, `u`/`o` forward-left/right, `m`/`.`
reverse while steering, `j`/`l` steer without moving, **`k` stop**. The truck keeps the last
command until you press another key. Teleop starts at 0.5 m/s and 1.0 rad/s; `w`/`x` change
speed, `e`/`c` change turn rate. Speed is capped at 1.0 m/s. The tightest turn is a 0.38 m radius
(30 degree wheel lock), so turn rate above speed / 0.38 makes no difference.

## Terminal 4: LiDAR in RViz

```bash
cd ~/mtr-lidar-starter
source nav2_ws/truck_env.sh
GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA \
  rviz2 -d nav2_ws/src/truck_sim/rviz/truck.rviz --ros-args -p use_sim_time:=true
```

The saved view follows the truck from behind and shows the truck model, TF axes, labelled axes
for both IMU frames (`bno055` on the chassis, `lidar_imu` in the LiDAR), the raw cloud
(`/lidar/points_raw`, small red points) and the filtered cloud (`/lidar/points`, coloured by
height). Red points without coloured ones on top are what the self-filter removed: the cab roof
and the front wheels. Untick the raw display to see only what downstream code receives.

## Interfaces

| Topic | Type | Frame | Rate |
|---|---|---|---|
| `/cmd_vel` (input) | `geometry_msgs/Twist`: linear.x m/s, angular.z rad/s | | |
| `/lidar/points` | `PointCloud2`, self-filtered, best effort | `lidar_link` | 10 Hz |
| `/lidar/points_raw` | `PointCloud2`, straight from Gazebo, best effort | `lidar_link` | 10 Hz |
| `/bno055/imu` | `Imu` from the main BNO055, **with orientation**, best effort | `bno055` | 100 Hz |
| `/bno055/mag` | `MagneticField` from the BNO055, tesla, best effort | `bno055` | 100 Hz |
| `/lidar/imu` | `Imu` from the D1R's integrated IMU (optional), best effort | `lidar_imu` | 100 Hz |
| `/odom` | `Odometry`, from the wheels (drifts, especially in tight turns) | `odom` -> `base_link` | 50 Hz |
| `/tf`, `/tf_static` | odom -> base_link -> wheels, bno055, lidar_link -> lidar_imu | | |
| `/joint_states`, `/robot_description`, `/clock` | | | |

`base_link` is on the ground directly below the centre of the rear axle (+X forward, +Y left,
+Z up). `lidar_link` is the optical centre, 0.1235 m above the ground by default. `bno055` is the
board on the chassis deck midway between the axles (0.095, 0, 0.057). Both IMUs report
orientation in ENU (yaw 0 = the truck's spawn heading along world +X) and acceleration
including gravity (+9.81 m/s² on z at rest), like the real sensors. The BNO055 topics and frame
name default to those of the common ROS 2 `bno055` driver; set `bno055.imu_topic`, `mag_topic`
and `frame_id` to match ours. Fields in both
clouds: x, y, z, intensity, ring. `/lidar/points` contains only real returns (no-return rays
are dropped) and is unorganised (height 1).

## Changing the truck

**Everything** lives in `nav2_ws/src/truck_sim/config/truck.yaml`: body size, wheelbase, track,
wheel size and grip, masses, payload mass and centre of mass, steering limit, speed and
acceleration limits, LiDAR mount position and tilt, field of view, samples, range and noise,
BNO055 mount, topics, frame, rate and noise, the LiDAR IMU switch, offset, topic, rate and noise,
the self-filter box, and the spawn pose. Obstacles are in `config/world.yaml`.
After a change, restart Terminal 1; the launch prints the LiDAR resolution and payload it used.

Self-filter: each point is transformed into `base_link` using the configured mount, so a tilted
LiDAR is handled. Points inside a box around the truck are removed. By default the box is built
from the body, the wheels at full steering lock and the LiDAR, enlarged by `self_filter.margin`
plus 3 x `lidar.noise_stddev` (currently x -0.067 to 0.257, y +/-0.128, z -0.04 to 0.182 m). It
is printed at startup. Set `box_min`/`box_max` to override it. If you move the LiDAR,
also check `lidar.mount.z`: it does not follow `body.height` automatically.

## Troubleshooting

| Symptom | Likely cause and fix |
|---|---|
| `Package 'truck_sim' not found` | Build first, then `source nav2_ws/truck_env.sh` in that terminal. |
| No points in RViz, or `ros2 topic hz` shows nothing | Terminal 1 is not running, or that terminal skipped `source nav2_ws/truck_env.sh`. In RViz, the displays must stay on Best Effort. |
| Times jump, two trucks, odd point counts | Two simulations are running, or the boat is running. Stop everything and check `pgrep -af "gz sim"`, then `pkill -f "gz sim"` if needed. |
| Truck does not move | Click the teleop terminal first. Check `ros2 topic echo /cmd_vel`. `j`/`l` only turn the wheels; use `u`/`o` to drive while turning. |
| Truck keeps driving | Teleop repeats the last key. Press `k`. |
| Gazebo window black or crashing | Try `bash nav2_ws/truck_gui.sh --render-engine ogre`, or skip it and use RViz. |
| A config edit has no effect | Restart Terminal 1. Rebuild only after adding new files. |

## Known limits

- **Drive is velocity-controlled.** Gazebo's AckermannSteering sets the rear wheel speeds
  directly, so motor torque, battery voltage and gearing are not modelled. A heavier payload changes
  weight transfer, grip, body roll and tipping in turns, but not straight-line acceleration
  (that is `drive.max_acceleration`).
- No command timeout: the truck keeps its last `/cmd_vel` if the teleop is closed mid-drive.
  Press `k` before closing it. A safety gate like the boat's comes with navigation (step 2).
- The LiDAR is ideal apart from gaussian range noise: no beam divergence, no multi-return
  behaviour, no motion distortion, and anything closer than 0.1 m is invisible, including the
  sensor's own housing.
- The ground is a perfectly flat, uniform-grip plane.
- IMU orientation is Gazebo's true orientation: no fusion error, heading drift, magnetic
  disturbance from the motor, or calibration phase. Its covariance is published as zeros, and so
  is the magnetometer's. Gyro and accelerometer have gaussian noise with matching covariances,
  but no bias. The magnetic field is Gazebo's default (48.6 µT), not our location's, and the
  reported heading is relative to world +X, not to magnetic north.
- Dimensions are the spec values; the wheels (0.152 m across their outer faces) are wider than
  the 0.115 m body. Replace them with measurements of the real truck.
