# Improvements

Open work on the real truck, roughly by priority. Numbers are measurements from the December 2026
tests on the Orange Pi unless marked as estimates.

## 1. Safety (do first)

- [ ] **Microcontroller failsafe between Pi and truck.** Pi sends speed/steering over USB/UART to
  an ESP32 or STM32 that drives the MCP4728 and goes to neutral by itself if the Pi is silent for
  ~150 ms. Powered **separately** from the Pi (only ground shared). Today: Pi crash = DAC holds
  its last value (truck keeps driving); Pi power loss = DAC at 0 V = full reverse + full right.
  Keep the MCP4728 (12-bit, 1 mV steps, internal reference): the original ESP32's built-in DAC is
  8-bit (~13 mV steps), VDD-referenced and non-linear near 0 V (full right steering is 0.04 V).
- [ ] **Passive neutral when everything is unpowered**: pull resistors to the neutral voltages on
  the remote's inputs, or a relay back to the original potentiometers.
- [ ] **Verify the kill switch**: does switching the remote off stop the truck? (untested)
- [ ] **Centre the steering when pot_driver exits** (today only the throttle goes to neutral; it
  left the steering at ~30 % right).
- [ ] Stall detection uses the same speed estimate as the controller; it did not fire while the
  odometry was broken. Consider a second, independent check (wheel encoder).

## 2. Driving

- [ ] **Planning-map memory 0.5 s -> ~3 s** (keep the local map at 0.5 s). With 0.5 s the planner
  forgets the box as soon as it leaves the forward view: 11 replans flipping left/right, then
  boxed in (run of 2026-12-01).
- [ ] **Enable reverse** (`reverse:=true`) so recovery can back out. First test reverse straight
  after driving forward: many RC controllers brake first (then `reverse_mode: brake_first`).
- [ ] **Measure the steering lock** with a full-lock circle (estimated 15-20 deg; 15 used -> 0.78 m
  turning radius). A tighter real radius lets the planner fit through smaller gaps.
- [ ] **Throttle -> speed table** (15 / 20 / 25 %; 25 % reached ~0.4-0.47 m/s) and re-tune the
  speed controller (gains are from simulation, ki lowered to 0.05).
- [ ] **Stopping distance** at 0.2 / 0.3 / 0.4 m/s (coasts ~14 cm from 0.3 m/s); set the gate's
  `deceleration` from it and lower `stop_reserve` (0.40 m) if safe.
- [ ] Wheel encoder: real speed and odometry when the LiDAR sees nothing (empty hallways).

## 3. Perception

- [ ] Obstacles lower than 7 cm are treated as floor (floor noise is ~1.2 cm). Test 3 / 5 / 10 cm
  objects and lower the threshold if the ground filter allows.
- [ ] Gate reacts per LiDAR **frame** (100 ms). Per-packet processing would gain ~50 ms; worth it
  above ~0.5 m/s.
- [ ] LiDAR roll measured -4.9 deg and -1.6 deg in two spots (truck sits differently); the
  per-scan floor fit handles it, but check the mount.

## 4. Sim-to-real (make the simulator predictive)

Today a configuration tested in the simulator does **not** reliably carry over: the logic is
identical, but geometry, motor model, LiDAR model and the configuration itself differ.

- [ ] **One configuration for both**: run the simulation from `truck_real.yaml` through the same
  overrides as `real.launch.py` (footprint, 7 cm floor cut, ground filter, decaying memory, gate).
- [ ] **Calibrate `remote_sim`** with the measured truck: start 0.43 / 0.34 position, ~18 %
  breakaway, throttle -> speed curve, coast deceleration ~0.3 m/s^2 (estimate from 14 cm at 0.3 m/s).
- [ ] **Realistic LiDAR model**: 1.2 cm floor noise, chassis pitch under acceleration/braking,
  mount tilt (4 deg down).
- [ ] **Replay real recordings in tests**: `ros2 bag record` a few drives and run them through
  odometry, ground filter and costmaps in CI. Both real bugs found so far would have shown up.
- [ ] **Scorecard**: same scenario in sim and on the truck (e.g. around a box to 3.5 m); compare
  path, speed profile, stopping distance, closest approach.

## 5. Visualization (`truck_viz`, port 8090)

- [ ] Show the **local costmap** too (the controller's "collision ahead" comes from it, not from
  the planning map shown now).
- [ ] Planning map is published only 1x/s (`publish_frequency: 1.0`): raise to ~5 Hz.
- [ ] Push updates (WebSocket) and a smaller payload instead of polling 110 KB every 200 ms.
- [ ] Less camera smoothing (~0.5 s lag now).

## 6. Performance

- [ ] Controller could run at 20 Hz (10 Hz now) for higher speeds.
- [ ] `pot_driver` and `truck_viz` use ~30 % of a core each (Python); fine today (Pi 83 % idle).

## 7. Tests

The unit tests (truck_hw 52, truck_sim 60, run in CI on every PR) check the logic well, but every
bug that mattered on the real truck slipped past them: no test starts a ROS node or the launch
file, and all test data is synthetic, built on the simulator's assumptions.

- [ ] **Launch smoke test**: start `real.launch.py backend:=mock` with fake LiDAR and IMU
  publishers; check every node stays up, topics flow at the expected rates and no NaN appears.
  Would have caught the EKF NaN, the IMU node's duplicate parameter, the Humble plugin names and
  the footprint that never reached the costmaps.
- [ ] **Replay recorded real data** (`ros2 bag record` of a few drives) through odometry, ground
  filter, costmaps and gate, with expected results. Would have caught the odometry degeneracy
  and the floor-pitch bug without the truck.
- [ ] **End-to-end test**: goal past a box in a small fake world; check the commands steer around
  it and stop at the goal, and that DAC positions stay within limits.
- [ ] Fewer "the setting landed in the right dict" tests, more behaviour tests.
- [ ] Turn on `enforce_admins` for `main` once the team is active (owners can bypass today).

## 8. Process

- Run on the target hardware early; treat working hardware code (`truck_scripts/`) as the spec.
- Mark simulation-derived numbers as provisional in the configs.
