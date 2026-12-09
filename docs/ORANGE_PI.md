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
- **YOLO** on the NPU (add `start_camera:=true start_yolo:=true`): boxes drawn on the camera at
  `http://<pi-ip>:8082`, results on `/camera/detections` (`ros2 topic echo /camera/detections`).
  Set up once: see [YOLO on the Orange Pi](#yolo-on-the-orange-pi)
- **Preview a plan (nothing moves):** `python3 nav2_ws/plan_preview.py 3.0 --clear`
- **Drive to a point** (m ahead, m left of the truck): `python3 nav2_ws/go_to.py 3.5`
  - stand **behind** the truck; Ctrl+C cancels and disarms
  - if the script is killed (not Ctrl+C) Nav2 keeps driving: emergency stop with
    `ros2 service call /nav/arm std_srvs/srv/SetBool '{data: false}'` or the truck's power switch
- **Obstacle stop test:** `python3 nav2_ws/obstacle_stop_test.py --speed 0.3`

## YOLO on the Orange Pi

`yolo_node` runs YOLO on the camera images and publishes `/camera/detections`
(`vision_msgs/Detection2DArray`, stamped with each image's capture time). It needs the camera node
running. If the model fails to load, it logs why and publishes nothing; the truck drives as before.

**NPU (the default, issue #4: 15+ fps without loading the CPU).** The model runs INT8 on one of the
RK3588's three NPU cores; the CPU only scales the frame (~1 ms) and decodes the few boxes above the
score threshold in numpy (`truck_hw/detectors.py`). No torch or Ultralytics on the Pi.

```bash
# 1. On x86 Linux (laptop, WSL or Colab; Rockchip's converter does not run on the Pi):
nav2_ws/export_yolo_rknn.sh ~/truck_frames      # or with no argument: calibrate on COCO128
scp -r yolo26n_rknn_model uwmtr@<pi-ip>:models/

# 2. On the Pi, once (needs internet: the truck's hotspot has none):
sudo cat /sys/kernel/debug/rknpu/version        # NPU driver; 0.9.x is fine for runtime 2.3.2
ls /usr/lib/librknnrt.so || echo "copy librknnrt.so 2.3.2 from github.com/airockchip/rknn-toolkit2"
pip install --user rknn-toolkit-lite2==2.3.2 opencv-python-headless
sudo apt-get install -y ros-humble-vision-msgs
cd ~/test-rover/nav2_ws && colcon build --base-paths src --symlink-install --packages-select truck_hw

# 3. Run (yolo.model in truck_hw_pi.yaml already points at ~/models/yolo26n_rknn_model):
ros2 launch truck_hw real.launch.py part:=sensors start_camera:=true start_yolo:=true
```

Open `http://<pi-ip>:8082`: the status line shows FPS and milliseconds per frame (boxes are only
drawn and JPEG-encoded while a viewer is open). Check the load with `htop` and
`sudo cat /sys/kernel/debug/rknpu/load`.

Tested so far (2026-12-09, not on the truck yet): the export, and the numpy decode against
Ultralytics' own and against Rockchip's INT8 simulator (same people found, boxes within a few
pixels). Still to check on the Pi: that rknn-toolkit-lite2 2.3.2 imports next to the NumPy 2.x in
`~/.local` (if not, run yolo_node with `PYTHONNOUSERSITE=1` and the system NumPy), and the real FPS.
Ultralytics measured ~41 ms per 640x640 frame for YOLO26n INT8 on an RK3588 (about 24 fps); our
384x640 input is 40 % smaller, so expect roughly 25-35 ms (a guess until measured).

**CPU (a laptop, or a first test).** Point `model:=` at a normal `.pt` file; this needs Ultralytics
(`pip install --user ultralytics`, which brings torch) and gives a few frames per second on the Pi.

## Camera calibration

Two parts, both re-runnable, both with the same checkerboard (print it centred on a stiff board,
about 60 x 45 cm, e.g. 10 x 7 squares of 5 cm = 9 x 6 inner corners).

**1. Intrinsics (the lens).** `config/camera_intrinsics.yaml` ships a GUESS (100 deg FOV, no
distortion). Replace it with a real calibration:

```bash
sudo apt-get install -y ros-humble-camera-calibration
ros2 run camera_calibration cameracalibrator --size 9x6 --square 0.05 --no-service-check \
  --ros-args -r image:=/camera/image_raw
# move the board around (all corners of the image, near, far, tilted) until CALIBRATE lights up,
# press CALIBRATE, then SAVE: /tmp/calibrationdata.tar.gz
tar -xzf /tmp/calibrationdata.tar.gz -C /tmp ost.yaml
cp /tmp/ost.yaml ~/test-rover/nav2_ws/src/truck_hw/config/camera_intrinsics.yaml
```

The lens is wide (~100 deg): give it plenty of samples near the image corners, where the
distortion is strongest.

**2. Extrinsics (camera <-> LiDAR).** `camera.mount` in `truck_hw_pi.yaml` places the camera in
`lidar_link`; the launch publishes it as TF `lidar_link -> camera_link -> camera_optical_frame`
whenever the camera runs. Tape-measure x/y/z into it first, then fit it:

```bash
python3 nav2_ws/camera_lidar_calib.py --board 9x6 --square 0.05
```

Stand the board free (on a stand or chair back) and take 8-12 samples (Enter each time): near and
far, left and right, low and high, turned a little. `q` fits it, prints the `camera.mount` block
to paste, the error per sample (aim for under 3 cm RMS), and writes `~/camera_lidar_check.jpg` with
the LiDAR points drawn on the image so you can see that edges line up. Re-run after touching the
camera or LiDAR mount.

## Known limits (see `IMPROVEMENTS.md`)

- If the Pi crashes the DAC holds its last value; if it loses power the outputs drop to 0 V
  (full reverse + full right). Stay within reach; a microcontroller failsafe is the fix.
- No brake: neutral only coasts (~14 cm from 0.3 m/s).
- Reverse is off (`reverse:=false`); the LiDAR cannot see behind.
- Forward-only LiDAR, 0.5 s obstacle memory: obstacles beside the truck are forgotten quickly.
