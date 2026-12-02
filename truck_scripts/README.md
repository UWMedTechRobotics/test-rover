# Truck scripts (standalone, no Nav2)

The first, hand-written control scripts for the truck. They talk to the hardware directly and are
the **reference for hardware facts** (DAC voltages, directions, IMU mounting): the Nav2 stack in
`nav2_ws/` takes its values from here.

| Script | What it does |
|---|---|
| `car_control.py` | Web page (port 8000) to drive by hand. Defines the DAC voltages: steering 2.90 / 1.66 / 0.04 V (left / centre / right), throttle 0.58 / 1.58 / 2.93 V (reverse / neutral / forward), MCP4728 internal 4.096 V reference |
| `drive_test.py` | Steering sweep + a short throttle pulse from code (wheels up first) |
| `bno055.py` | BNO055 reader, I2C bus 5 at 0x29, axis remap for the edge-mounted board |
| `heading_hold.py` | Drive straight holding the IMU heading (`--stand` = steering only) |
| `lidar_stop.py` / `run_lidar_stop.sh` | Drive straight and stop for obstacles (per-scan floor fit) |
| `save_neutral.py` | Save steering centre + throttle neutral as the DAC's power-up output |

Run from this folder, e.g. `python3 drive_test.py --steer-only`. Startup order: DAC at neutral ->
remote on -> truck on -> script. See `../docs/ORANGE_PI.md`.
