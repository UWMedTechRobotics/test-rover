# test-rover

An RC pickup truck that drives itself: a Seyond D1R LiDAR and a BNO055 IMU on an Orange Pi 5 Plus,
LiDAR odometry, Nav2 path planning, a safety gate, and an MCP4728 DAC that moves the remote
control's sticks. Built to test autonomy (perception, planning, safety) on a small platform.

**Status (December 2026):** drives itself to a goal a few metres ahead and around an obstacle at
~0.3 m/s, and stops for obstacles in its path. Indoors, with someone in reach. See
[What works and what doesn't](#what-works-and-what-doesnt).

## How it works

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/pipeline-dark.svg">
  <img alt="How the truck drives: LiDAR and IMU give the position; the planner and controller turn a goal into speed and steering; the safety gate reads LiDAR obstacles directly and can stop the truck before the motor driver." src="docs/img/pipeline-light.svg" width="100%">
</picture>

*The planner and controller each keep a map of obstacles; the safety gate (red) skips the maps
and checks the latest LiDAR points itself, so it can stop the truck even when a map is stale.
Diagram source: [`docs/img/make_pipeline.py`](docs/img/make_pipeline.py).*

- **No wheel encoders, no GPS:** the truck's position comes from matching LiDAR scans (GICP),
  fused with the IMU heading. Position is relative to where the truck started.
- **Planner:** Smac Hybrid-A* (car-like paths, forward first). **Controller:** Regulated Pure
  Pursuit. **Obstacle maps** fade obstacles that leave the LiDAR's forward view.
- **Safety gate:** starts disarmed; stops on obstacles ahead, stale sensors or lost tracking.
- **Live 3D view** in a browser while it drives (port 8090).

## Run it

| | Guide |
|---|---|
| **Real truck** (Orange Pi 5 Plus, Ubuntu 22.04, ROS 2 Humble): wiring, setup, startup order, commands | [`docs/ORANGE_PI.md`](docs/ORANGE_PI.md) |
| **Simulation** (Gazebo, Ubuntu 24.04, ROS 2 Jazzy, on a laptop) | [`nav2_ws/README_truck.md`](nav2_ws/README_truck.md) |
| **Standalone hardware scripts** (no Nav2: drive by hand, drive straight, stop for obstacles) | [`truck_scripts/`](truck_scripts/) |

Typical session on the truck:

```bash
cd ~/test-rover && source nav2_ws/truck_env.sh
ros2 launch truck_hw real.launch.py max_speed:=0.35     # starts DISARMED
python3 nav2_ws/go_to.py 3.5                            # in another terminal: 3.5 m ahead
# live view: http://<pi-ip>:8090
```

## Safety

- **Startup:** DAC at neutral -> remote on -> truck on -> software. **Shutdown:** truck -> remote -> Pi.
- Stay within reach. If the Pi crashes, the DAC keeps its last output (the truck keeps going); if
  the Pi loses power, the outputs drop to 0 V (full reverse + full right).
- No brake: "stop" means neutral, and the truck coasts.
- Reverse is off by default; the LiDAR cannot see behind.
- Emergency stop from a terminal: `ros2 service call /nav/arm std_srvs/srv/SetBool '{data: false}'`.

## What works and what doesn't

| Works (tested on the truck) | Not yet |
|---|---|
| LiDAR odometry (1.74 m measured vs 1.73 m real over a straight run) | Long drives (no loop closure; drift) |
| Planning around an obstacle and arriving within 5 cm of the goal | Reverse / backing out when boxed in |
| Stopping for obstacles ahead (~0.3 m to spare at 0.3 m/s) | A failsafe that works when the Pi dies |
| Live 3D view | Feature-poor spaces (empty hallways) |

The full list, safety first: [`IMPROVEMENTS.md`](IMPROVEMENTS.md).

## Repository layout

| Path | What |
|---|---|
| `nav2_ws/src/truck_hw/` | Real-truck layer: motor driver and DAC, BNO055 node, ground filter, 3D view, `real.launch.py`. **Real-truck settings:** `config/truck_real.yaml` (dimensions, LiDAR mount, maps, gate), `config/truck_hw_pi.yaml` (DAC calibration, speed control) |
| `nav2_ws/src/truck_sim/` | Navigation core shared with the simulation: LiDAR odometry, safety gate, Nav2 config and behaviour trees, Gazebo world and truck model |
| `nav2_ws/*.py` | Tools: `go_to.py`, `plan_preview.py`, `obstacle_stop_test.py`, `lidar_floor_fit.py` |
| `truck_scripts/` | The first hand-written hardware scripts; the reference for hardware facts (DAC voltages, IMU mounting) |
| `lidar_driver_fix/` | Crash fix for the LiDAR driver on the Pi |
| `docs/` | Pi guide, and what changed from the simulation-only version |
| `TRUCK_PROGRESS.md` | Simulation development log (November 2026) |
| `nav2_ws/src/vrx_nav2/`, `src/mtr_lidar_starter/`, `scripts/vrx-*` | Boat (VRX) code this repo grew out of; not used by the truck (decision pending) |

## Contributing

1. Make a branch, commit, push, open a pull request. `main` is protected: it needs **1 approval**
   and passing **tests**.
2. Fill in the PR template, especially **how it was tested** and whether it changes how the
   truck drives.
3. Hardware facts (voltages, directions, mounting) come from the real truck and `truck_scripts/`,
   not from assumptions: measure, then write it into the config with the date.
4. Run the unit tests before pushing (no ROS needed):

```bash
cd nav2_ws/src/truck_hw && PYTHONPATH=.:../truck_sim python3 -m pytest -q test
cd ../truck_sim && PYTHONPATH=. python3 -m pytest -q test
```

## History and credits

The navigation stack and simulation were written by Jamerson2105 (Aghil), byeung1 and odozdee in
Gazebo (see `TRUCK_PROGRESS.md`); it was then ported to the Orange Pi and the real truck, see
[`docs/CHANGES_FROM_TRUCK_SIM.md`](docs/CHANGES_FROM_TRUCK_SIM.md). MIT licensed (`LICENSE`).
