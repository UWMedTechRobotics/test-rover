# Changes from the `truck-sim` branch (commit 75f6dac) to run the real truck

`truck-sim` (Aghil, Byeung1, m) was written and tested in Gazebo on ROS 2 Jazzy; its README said it
had never run on an Orange Pi, a DAC or the truck. Getting it to drive took about 80 % integration
and porting, 10 % tuning, and two real sim-to-real bugs. The planner, controller, behaviour tree,
gate and speed-control **logic** are unchanged.

## 1. Run on the Pi (Jazzy -> Humble)

| Change | Why |
|---|---|
| `truck_env.sh` falls back to Humble, sources the LiDAR workspace | hard-coded `/opt/ros/jazzy` |
| `for_humble()`: plugin names, single `progress_checker_plugin`, `Wait` behaviour | Humble registers `nav2_smac_planner/...`, `nav2_behaviors/...` |
| `to_pose_humble.xml`, `through_poses_humble.xml` | BehaviorTree.CPP v3: no v4 format, no `Sleep` node |
| `ekf_for_humble()`: 15 x 15 process noise | the 15-value diagonal made the EKF output NaN |
| `mission.py`, `click_goal.py` read result fields safely | `error_code` / `error_msg` only exist in Jazzy |

## 2. Match the real hardware

| Change | Why |
|---|---|
| `bno055_i2c` node | Jazzy-only apt driver; our board is on I2C bus 5 at 0x29 and mounted on its edge |
| LiDAR from `seyond_mapping`'s driver; new `seyond.yaml` | official driver never built here; the existing one works |
| DAC `reference: internal` (4.096 V) | the repo scaled outputs by the supply voltage; `car_control.py` uses the internal reference |
| DAC values from `car_control.py` (1.58 / 2.93 / 0.58 V, 1.66 / 2.90 / 0.04 V) | repo values were placeholders |
| `dac_tool` prints its config, prefers `truck_hw_pi.yaml` | calibration must not use placeholders |

## 3. Bugs found on the real truck

| Bug | Symptom | Fix |
|---|---|---|
| Odometry degeneracy check compared forward with **vertical** | every scan "degenerate": drove 1.8 m, estimated 0.33 m; went 0.36 m/s for a 0.15 limit | compare horizontal directions only (now 1.74 m measured vs 1.73 m real) |
| Floor removal assumed a rigid, fixed tilt | chassis pitch made the floor ahead a wall: "collision ahead", "start in lethal space" | `ground_filter` fits the floor every scan |
| 4 cm obstacle height | ~5 floor-noise points/scan marked at the nose (real noise ~1.2 cm) | 7 cm |
| Self-filter ended at 0.29 m | truck saw its own bumper (to 0.33 m) | filter to 0.36 m |
| Approaching-obstacle check | timing leaked own motion: phantom 1.27 m/s, stopped mid-run | 0.9 m/s over 3 scans |
| Obstacles never forgotten | people walking past left permanent trails | spatio-temporal voxel layer (decay) |
| Truck did not pull away | 16-18 % throttle below static friction, 6 s stuck, recovery | breakaway effort (~18 %) |
| Lone LiDAR points above the floor | ~10 stray points/scan, some in the path: false "collision ahead" | `ground_filter` drops points without neighbours (`remove_isolated`, min 3 points in a 15 cm block) |

## 4. Real-truck values (`truck_real.yaml`, `truck_hw_pi.yaml`)

| | Simulation | Real truck | From |
|---|---|---|---|
| Outline | 0.244 x 0.152 m | 0.325 x 0.145 m (0.25 ahead / 0.075 behind rear axle) | measured |
| Wheelbase | 0.19 m | 0.20 m | measured |
| LiDAR mount | 0.12 m, level | 0.19 m up, 4.0 deg down, -1.6 deg roll, 0.19 m ahead | floor fit |
| Steering lock / radius | 30 deg / 0.40 m | 15 deg / 0.78 m | estimate (15-20 deg) |
| Costmap footprint | fixed sim string | from measured outline | was only used by the gate |
| Inflation | 0.45 m | 0.32 m | 0.26 m truck radius + 6 cm |
| Throttle start | placeholders | forward 0.43 (1.76 V), reverse 0.34 (1.39 V) | dac_tool |
| Throttle cap | 30 % of range | 20 % (1.85 V) | 25 % overshot to 0.47 m/s |
| Integral gain | 0.15 | 0.05 | overshoot at start |
| Gate stop reserve | 0.12 m | 0.40 m | truck only coasts |
| Obstacle memory | forever | 0.5 s (see IMPROVEMENTS.md) | user choice |
| Goal heading tolerance | 0.8 rad | 3.14 rad (any arrival heading) | the truck cannot turn in place |

## 5. Added

`truck_viz` (3D browser view), `go_to.py`, `plan_preview.py`, `obstacle_stop_test.py`,
`lidar_floor_fit.py`; tests 33 -> 52 (truck_hw) and 59 -> 60 (truck_sim).

## 6. Outside this repo (needed on the Pi)

LiDAR driver crash fix (`lidar_driver_fix/`), I2C bus 5 overlay, DAC neutral saved to EEPROM,
apt packages and `small_gicp`, old `mtr-boat.service` disabled. See `docs/ORANGE_PI.md`.
