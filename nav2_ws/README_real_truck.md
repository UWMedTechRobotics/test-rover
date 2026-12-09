# Real truck (Orange Pi + DAC + remote)

`truck_hw` runs the same LiDAR odometry, EKF, Nav2 and arming gate as the simulation, on the real
WPL D12. Only the two ends differ: real sensors in, and a DAC that replaces the two potentiometers
of the remote.

```
D1R driver -> lidar_adapter -> cloud_filter -> VGICP odometry --> EKF -> Nav2 -> arming gate (/cmd_vel)
BNO055 (apt driver) ------------------------------------------^                        |
                              pot_driver: speed control, steering table, limits <------+
                              -> DAC -> remote's pot inputs -> radio -> truck
```

> **Status: never run on an Orange Pi, a DAC or the real truck.** See "What was tested".

## 1. Read this before powering the motor

**A DAC holds its last voltage if the program crashes, the Pi freezes or a wire comes loose.** If that
voltage is "forward", the truck keeps driving. `pot_driver` goes to neutral on a stale command, pose
or gate, on overspeed (0.5 m/s), on a stall, and on Ctrl+C, SIGTERM, SIGHUP (SSH session closed), SIGQUIT
or the launch process dying, but not on `kill -9` or a frozen Pi. Losing Wi-Fi is **not** a stop: SSH may
take minutes to notice, and in tmux/screen it never matters. Keep the kill switch in your hand.
Do not drive untethered without both of these:

1. **Watchdog relay on the throttle line.** A relay (or analogue switch) connects the remote's throttle
   input to the DAC only while a pulse arrives from the Pi; without pulses it connects to the
   original, spring-centred throttle pot (neutral). Set `safety.heartbeat_chip/line`: the pin
   toggles at 50 Hz while the loop runs and DAC writes succeed. Use a retriggerable one-shot
   (about 100 ms), not a level: a frozen pin can stay high.
2. **A kill switch a person can reach**: the truck's battery, or the remote's power switch *if you have
   verified* that the truck stops when the remote turns off (test it, wheels up).

Also save neutral as the DAC's power-up output (step 4).

## 2. Wiring

- Each pot has supply, wiper and ground. Disconnect the **wiper** and connect a DAC output in its
  place. Connect the DAC's VDD to the pot's **supply** pin and join the grounds (remote, DAC, Pi).
  The remote compares the wiper with that supply, so positions stay right as its battery sags.
- Measure the pot supply first. MCP4728 / MCP4725 need 2.7 V or more; below that, power the DAC
  from 3.3 V and use a divider. The Pi's I2C is 3.3 V: do not power the DAC from 5 V without a level shifter,
  and check the datasheet if the pot supply is below 3.0 V.
- Keep the original throttle pot: the watchdog falls back to it.
- BNO055 on UART, or on a different I2C bus from the DAC (it stretches the I2C clock).
- D1R on Ethernet.

## 3. Orange Pi 5 Plus setup

**OS: Ubuntu 24.04 (noble), arm64**, for ROS 2 Jazzy. Armbian publishes a 24.04 minimal image for this
board; Joshua-Riek's ubuntu-rockchip is archived (April 2026). Ubuntu 22.04 would mean Humble, which
these Nav2 settings and behaviour trees have not been tried on. Then, on the Pi:

```bash
git clone <this repo> ~/mtr-lidar-starter && cd ~/mtr-lidar-starter   # do not copy build/, install/ or .deps/
bash nav2_ws/setup_orangepi.sh      # ROS, Nav2, BNO055 + Seyond drivers, wheels, build, unit tests
```

- **DAC:** I2C2 on header pins 3 (SDA) and 5 (SCL), overlay `i2c2-m0`, seen as `/dev/i2c-2` in a user
  report on Armbian. Check with `i2cdetect -l`, then `i2cdetect -y 2` (MCP4728: 0x60).
- **BNO055:** enable a UART overlay and set `imu.uart_port`. The BNO055's PS1 pin selects UART.
- **LiDAR:** Seyond's driver v1.0.5 lists Hummingbird-D1 and Jazzy as supported, and its SDK (source
  code) has an arm64 build. The D1**R** is not named separately. Put one of the Pi's Ethernet ports
  on the LiDAR's subnet (driver default 172.168.1.10, so e.g. 172.168.1.100/24) and set `lidar_ip` in
  `truck_hw/config/seyond.yaml`. Check in RViz that a point in front has +X and one to the left +Y.
- **LiDAR time:** the gate refuses clouds more than 0.6 s off the Pi's clock. Sync the LiDAR (PTP: `linuxptp`
  is installed), or set `lidar.restamp: true` (adds the driver's delay to the odometry).
- Heading uses BNO055 IMU mode (no magnetometer): it drifts slowly, but is not pulled by the motor.
- Measure the real truck and edit `truck_sim/config/truck.yaml` (wheelbase, mounts), and
  `planning_area.yaml` for the room. Start the truck at the pose the map expects (0, 0, facing +X).

## 4. Calibrate (wheels off the ground)

```bash
ros2 run truck_hw dac_tool        # s 0.45, t 0.56, s+ s- t+ t-, n = neutral, q = quit
```

Before connecting the DAC, measure each pot's wiper/supply ratio at both end stops and at rest;
put these in `limits` and `neutral` of `truck_hw/config/truck_hw.yaml`. Then find, in steps of 0.005:
`forward_start`, `reverse_start` (wheels just turn), full positions, and whether reverse needs a
brake tap (`reverse_mode`). Steering: note the wheel angle at five or more positions. Then:

```bash
ros2 run truck_hw dac_tool --save-neutral   # power-up output = neutral
```

Set `calibrated: true`. Until then the driver refuses to open a real DAC.

## 5. First drives

1. `ros2 launch truck_hw real.launch.py backend:=mock` (after `source ~/seyond_ros_driver/install/setup.bash`): carry the truck around; check `/lidar/points`,
   `/odometry/filtered` and `/truck_hw/status` while pushing it by hand.
2. Wheels up, real DAC. Arm, send a goal, then kill each piece and check that the wheels stop:
   `pot_driver` (Ctrl+C **and** `kill -9`), the gate, the LiDAR cable, the remote, the Pi's power.
3. On the floor, tethered, `max_speed:=0.15`, then 0.3. `reverse:=true` only afterwards (default off).
4. Measure the real stopping distance: the gate assumes 0.8 m/s^2 and neutral only coasts.

```bash
ros2 service call /nav/arm std_srvs/srv/SetBool '{data: true}'
ros2 run truck_sim waypoints --real '[[1.0, 0, 0]]'     # or RViz "Nav2 Goal"
ros2 service call /nav/arm std_srvs/srv/SetBool '{data: false}'
```

Overspeed and stall faults stay latched until you disarm. Gazebo click-to-navigate is simulation only.

Forward-only drives with the rolling costmaps use the ray-cleared snapshot on
`/lidar/obstacle_memory`. A fresh background return can clear the old occupied voxels during
the next costmap update. A missing return leaves the last observation in place within LiDAR
range. Anything seen for 1 s or more is kept until the LiDAR sees through it. The memory runs
inside ground_filter (no second cloud subscription) at the 5 Hz local costmap rate and publishes
the grid when it changes.
The gate stops and disarms if `/lidar/obstacle_memory/heartbeat` goes stale. Inspect the grid and
`/nav/safety_status` during a tethered obstacle-crossing test. Set `costmap.obstacle_memory: false`
in the real truck YAML to use the earlier decay settings. Enabling reverse also uses those settings.
Do not publish `/cmd_vel` yourself: `pot_driver` ignores it unless the gate is armed, and then it
would compete with the gate.

## 6. Test the driver in Gazebo

The gate's output goes to `pot_driver` (mock DAC), then `remote_sim` (dead zone, lag, radio delay,
unknown motor strength), then the simulated truck:

```bash
bash nav2_ws/truck_nav_run.sh gate_cmd_out:=/gate/cmd_vel
HW=nav2_ws/src/truck_hw/config/truck_hw.yaml    # two more terminals
ros2 run truck_hw pot_driver --ros-args -p config:=$HW -p backend:=mock -p cmd_in:=/gate/cmd_vel -p use_sim_time:=true
ros2 run truck_hw remote_sim --ros-args -p config:=$HW -p use_sim_time:=true
```

## What was tested

On the laptop only (2026-11-24/25):

| Check | Result |
|---|---|
| Unit tests (`cd nav2_ws/src/truck_hw && python3 -m pytest test`) | 33 passed: DAC frames, limits, steering, reverse sequences, speed control, stall, overspeed |
| Speed gains | chosen from 72 simulated motors: no faults, max 0.40 m/s for a 0.3 m/s target, up to 4 s to start moving with the worst motor |
| 8 clicks in Gazebo through `pot_driver` + `remote_sim`, default motor | 8/8, true speed max 0.35 m/s, mean 0.28 for a 0.25-0.3 target |
| Same, weak and slow motor (gain 3.0, late start, lag 0.5 s) | first 7 clicks reached, true speed max 0.31 m/s; the laptop slept during the 8th, which was reached after it woke |
| Cut each input: time to neutral | command 0.30 s, measured speed 0.50 s, gate dead 0.48 s; disarm, overspeed and NaN 0.04-0.06 s |
| `real.launch.py backend:=mock`, no sensors | starts, no simulator clock anywhere, arming refused (stale_pose), throttle neutral |

Exit test (fake DAC, 3 rounds): INT, TERM, HUP, QUIT and killed parent all left 0.500 (neutral); `kill -9` left
the throttle on. Before 2026-11-25 HUP, QUIT and a killed parent left it on too.

**Not tested:** Orange Pi (CPU load), any DAC or I2C write, the heartbeat GPIO, the real remote, the D1R
driver, the real BNO055, reversing through the DAC, real stopping distance. The simulated motor has
no stiction, and 0.3 m/s is about 5 % of the D12's ~20 km/h top speed, so smooth crawling is the
biggest unknown.
