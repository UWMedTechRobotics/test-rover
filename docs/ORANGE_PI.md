# Running the real truck on the Orange Pi 5 Plus

Tested on the team's Orange Pi 5 Plus (Ubuntu 22.04, ROS 2 Humble) with the Seyond D1R LiDAR,
a BNO055 IMU and an MCP4728 DAC in place of the remote's potentiometers (December 2026).

## Hardware

| Part | Connection | Notes |
|---|---|---|
| MCP4728 DAC | I2C bus 2 (header pins 3/5), address 0x60, powered from the Pi's 3.3 V | Channel A = steering, B = throttle. Internal 4.096 V reference. Neutral saved as power-up output (`truck_scripts/save_neutral.py`) |
| BNO055 IMU | I2C bus 5 (header pins 27 SDA / 28 SCL, 17 = 3.3 V), address 0x29 | Mounted on its edge; the driver remaps the axes. Needs the `rk3588-i2c5-m3` overlay |
| Seyond D1R LiDAR | Ethernet `enP3p49s0` = 172.168.1.5/24, LiDAR at 172.168.1.10 | Own power supply |
| Arducam UC-684 camera | USB (UVC), named `/dev/mtr_camera` by `config/99-mtr-camera.rules` | Sony IMX291, 2 MP, wide-angle M12 lens; same model as the boat. Off unless `start_camera:=true` |

## One-time setup

```bash
# 1. I2C bus 5 for the IMU (then reboot)
sudo sed -i 's|^U_BOOT_FDT_OVERLAYS=.*|U_BOOT_FDT_OVERLAYS="device-tree/rockchip/overlay/rk3588-i2c2-m0.dtbo device-tree/rockchip/overlay/rk3588-i2c5-m3.dtbo"|' /etc/default/u-boot
sudo u-boot-update

# 2. ROS packages
sudo apt-get install -y ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-robot-localization \
  ros-humble-xacro ros-humble-spatio-temporal-voxel-layer python3-colcon-common-extensions

# 3. small_gicp (LiDAR odometry) into the repo's git-ignored deps folder
cd ~/test-rover/nav2_ws
pip download small_gicp --no-deps -d /tmp/wheels
pip install --no-deps --target .deps/truck_python /tmp/wheels/small_gicp-*.whl

# 4. LiDAR driver workspace (seyond_mapping): apply ../lidar_driver_fix, then build it
# 4b. Camera: GStreamer + OpenCV, and the rule that names the Arducam /dev/mtr_camera
sudo apt-get install -y python3-gi python3-opencv gstreamer1.0-tools gstreamer1.0-plugins-good v4l-utils
sudo cp nav2_ws/src/truck_hw/config/99-mtr-camera.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger   # then unplug and replug the camera
ls -l /dev/mtr_camera                                         # should point to a /dev/videoN
# 5. Build this workspace
source /opt/ros/humble/setup.bash
colcon build --base-paths src --symlink-install --packages-select truck_sim truck_hw
```

Calibration is in `nav2_ws/src/truck_hw/config/truck_hw_pi.yaml` (DAC) and `truck_real.yaml`
(dimensions, LiDAR mount, costmaps, gate). Re-measure the LiDAR mount with
`python3 nav2_ws/lidar_floor_fit.py` after touching it. DAC start points: `ros2 run truck_hw dac_tool`
(wheels off the ground).

## Every session

**Startup order:** DAC at neutral (automatic after `save_neutral.py`) -> remote on -> truck on ->
software. **Shutdown:** truck off -> remote off -> Pi.

```bash
cd ~/test-rover && source nav2_ws/truck_env.sh
ros2 launch truck_hw real.launch.py max_speed:=0.35          # real DAC; starts DISARMED
# ros2 launch truck_hw real.launch.py backend:=mock          # everything except moving the truck
```

- **Live 3D view:** `http://<pi-ip>:8090` (LiDAR, obstacle map, planned path, gate state)
- **Camera** (add `start_camera:=true` to the launch command): live view at `http://<pi-ip>:8081`,
  images on `/camera/image_raw` (check with `ros2 topic hz /camera/image_raw`, about 30 Hz)
- **Preview a plan (nothing moves):** `python3 nav2_ws/plan_preview.py 3.0 --clear`
- **Drive to a point** (m ahead, m left of the truck): `python3 nav2_ws/go_to.py 3.5`
  - stand **behind** the truck; Ctrl+C cancels and disarms
  - if the script is killed (not Ctrl+C) Nav2 keeps driving: emergency stop with
    `ros2 service call /nav/arm std_srvs/srv/SetBool '{data: false}'` or the truck's power switch
- **Obstacle stop test:** `python3 nav2_ws/obstacle_stop_test.py --speed 0.3`

## Known limits (see `IMPROVEMENTS.md`)

- If the Pi crashes the DAC holds its last value; if it loses power the outputs drop to 0 V
  (full reverse + full right). Stay within reach; a microcontroller failsafe is the fix.
- No brake: neutral only coasts (~14 cm from 0.3 m/s).
- Reverse is off (`reverse:=false`); the LiDAR cannot see behind.
- Forward-only LiDAR, 0.5 s obstacle memory: obstacles beside the truck are forgotten quickly.
