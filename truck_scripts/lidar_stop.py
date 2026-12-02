#!/usr/bin/env python3
"""
Step 3: drive forward (holding heading with the IMU) and STOP for obstacles seen by the lidar.

Run with:  ./run_lidar_stop.sh [options]     (sources ROS and starts the lidar driver for you)

  ./run_lidar_stop.sh --watch          # NO driving: prints distance to the nearest obstacle ahead.
                                       # Walk in front of the truck / hold a box to check it.
  ./run_lidar_stop.sh                  # drive at 40% until something is within 1.0 m (max 30 s)
  ./run_lidar_stop.sh --throttle 0.3 --stop 1.5 --time 15

Corridor watched (lidar frame: x forward, y left, z up, origin at the lidar):
  x from --min-x to --look m ahead, |y| <= --half-width, and z from (floor + --floor-margin)
  up to --top. Floor is at z = -LIDAR_HEIGHT.

Safety: stops on Ctrl+C, IMU error, lidar silence (> 0.3 s without a scan), or after --time.
Startup order as always: DAC is at neutral -> controller on -> truck on -> run this.
"""

import argparse
import math
import os
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bno055 import BNO055, MODE_IMU  # noqa: E402
from car_control import Car          # noqa: E402

LIDAR_HEIGHT = 0.182      # m, lidar above the ground (top of the cab)
MAX_THROTTLE = 0.5
MAX_STEER = 0.7
LIDAR_TIMEOUT = 0.3       # s without a scan -> stop
MIN_POINTS = 15           # an "obstacle" needs at least this many points (ignores stray noise)

WS = os.path.expanduser("~/lidar/inno-lidar-sdk/ros2_mapping_ws")
DRIVER_CMD = ["ros2", "run", "seyond_mapping", "seyond_pointcloud_node", "--ros-args",
              "--params-file", f"{WS}/src/seyond_mapping/config/mapping.yaml",
              "-r", "points:=/seyond/points"]


def wrap180(deg):
    return (deg + 180.0) % 360.0 - 180.0


def cloud_xyz(msg):
    """PointCloud2 -> (N,3) float32 array, without per-point Python loops."""
    offs = {f.name: f.offset for f in msg.fields}
    dt = np.dtype({"names": ["x", "y", "z"], "formats": ["<f4"] * 3,
                   "offsets": [offs["x"], offs["y"], offs["z"]], "itemsize": msg.point_step})
    a = np.frombuffer(msg.data, dtype=dt, count=msg.width * msg.height)
    return np.stack([a["x"], a["y"], a["z"]], axis=1)


class LidarStop(Node):
    def __init__(self, args):
        super().__init__("lidar_stop")
        self.args = args
        self.nearest = math.inf          # m to nearest obstacle in the corridor
        self.n_in_corridor = 0
        self.last_scan = 0.0
        # Floor plane in the lidar frame: z = a*x + b*y + c. The lidar is not mounted
        # perfectly level (measured ~3.7° nose-down, ~4.9° roll) and the truck pitches when
        # it accelerates/brakes, so the plane is re-fitted every scan instead of assumed flat.
        self.plane = np.array([0.0, 0.0, -LIDAR_HEIGHT])
        self.create_subscription(PointCloud2, "/seyond/points", self.on_cloud, qos_profile_sensor_data)

    def fit_floor(self, p):
        """Refit the floor plane from points near the current estimate; keep the old one if the fit looks wrong."""
        a, b, c = self.plane
        near = (p[:, 0] > 0.3) & (p[:, 0] < 5.0) & (np.abs(p[:, 1]) < 1.5)
        q = p[near]
        q = q[np.abs(q[:, 2] - (a * q[:, 0] + b * q[:, 1] + c)) < 0.05]
        if len(q) < 300:
            return
        A = np.c_[q[:, 0], q[:, 1], np.ones(len(q))]
        new, *_ = np.linalg.lstsq(A, q[:, 2], rcond=None)
        pitch, roll = math.degrees(math.atan(new[0])), math.degrees(math.atan(new[1]))
        if abs(pitch) < 15 and abs(roll) < 15 and abs(-new[2] - LIDAR_HEIGHT) < 0.08:
            self.plane = new

    def on_cloud(self, msg):
        a = self.args
        p = cloud_xyz(msg).astype(np.float64)
        self.fit_floor(p)
        pa, pb, pc = self.plane
        height = p[:, 2] - (pa * p[:, 0] + pb * p[:, 1] + pc)     # height above the floor
        m = ((p[:, 0] > a.min_x) & (p[:, 0] < a.look) &
             (np.abs(p[:, 1]) <= a.half_width) &
             (height > a.floor_margin) & (p[:, 2] < a.top))
        xs = p[m, 0]
        self.n_in_corridor = len(xs)
        if len(xs) >= MIN_POINTS:
            # distance of the MIN_POINTS-th closest point: robust against a few noisy points
            self.nearest = float(np.partition(xs, MIN_POINTS - 1)[MIN_POINTS - 1])
        else:
            self.nearest = math.inf
        self.last_scan = time.monotonic()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--watch", action="store_true", help="don't drive, just print obstacle distance")
    ap.add_argument("--throttle", type=float, default=0.4)
    ap.add_argument("--stop", type=float, default=1.0, help="stop when an obstacle is closer than this (m)")
    ap.add_argument("--time", type=float, default=30.0, help="max seconds of driving")
    ap.add_argument("--settle", type=float, default=5.0)
    ap.add_argument("--kp", type=float, default=0.03)
    ap.add_argument("--half-width", type=float, default=0.25, help="corridor half width (m)")
    ap.add_argument("--look", type=float, default=4.0, help="how far ahead to look (m)")
    ap.add_argument("--min-x", type=float, default=0.05, help="ignore points closer than this (truck itself)")
    ap.add_argument("--floor-margin", type=float, default=0.06, help="ignore points this close to the floor (m)")
    ap.add_argument("--top", type=float, default=0.15, help="ignore points higher than this above the lidar (m)")
    ap.add_argument("--no-brake", action="store_true", help="just go neutral instead of a short brake pulse")
    ap.add_argument("--no-driver", action="store_true", help="don't start the lidar driver (already running)")
    args = ap.parse_args()
    throttle = max(0.0, min(MAX_THROTTLE, args.throttle))

    driver = None
    if not args.no_driver:
        driver = subprocess.Popen(DRIVER_CMD, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT,
                                  start_new_session=True)

    rclpy.init()
    node = LidarStop(args)
    car = imu = None

    def spin_for(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.0)
            time.sleep(0.005)

    try:
        print("waiting for lidar...")
        t0 = time.monotonic()
        while node.last_scan == 0.0:
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.monotonic() - t0 > 10:
                raise RuntimeError("no lidar scans after 10 s — is the lidar powered and connected?")
        print("lidar ok.")

        if args.watch:
            print("WATCH mode (no driving). Ctrl+C to quit.")
            while True:
                spin_for(0.2)
                d = "nothing" if math.isinf(node.nearest) else f"{node.nearest:4.2f} m"
                pa, pb, pc = node.plane
                print(f"\rnearest obstacle ahead: {d:>8}   ({node.n_in_corridor} pts)   floor: "
                      f"pitch {math.degrees(math.atan(pa)):+.1f}° roll {math.degrees(math.atan(pb)):+.1f}° "
                      f"height {-pc:.3f} m   ", end="", flush=True)

        imu = BNO055(mode=MODE_IMU)
        car = Car()
        print(f"settling {args.settle:.0f} s at neutral — keep the truck still...")
        end = time.monotonic() + args.settle
        while time.monotonic() < end:
            car.command(0.0, 0.0, armed=True)
            imu.euler()
            spin_for(0.02)
        target = imu.euler()[0]
        print(f"target heading {target:.1f}°, driving {throttle:.0%}, stop at {args.stop:.2f} m, max {args.time:.0f} s")

        reason = "time limit"
        end = time.monotonic() + args.time
        last_print = 0.0
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.0)
            now = time.monotonic()
            if now - node.last_scan > LIDAR_TIMEOUT:
                reason = "LIDAR SILENT"
                break
            if node.nearest < args.stop:
                reason = f"OBSTACLE at {node.nearest:.2f} m"
                break
            heading = imu.euler()[0]
            error = wrap180(target - heading)
            steer = max(-MAX_STEER, min(MAX_STEER, args.kp * error))
            car.command(steer, throttle, armed=True)
            if now - last_print > 0.25:
                d = "clear" if math.isinf(node.nearest) else f"{node.nearest:.2f} m"
                print(f"obstacle {d:>7}  heading err {error:+5.1f}°  steer {steer:+.2f}")
                last_print = now
            time.sleep(0.02)

        print(f"STOP: {reason}")
        if not args.no_brake and throttle > 0:
            # On RC controllers, reverse while moving forward = brake (not reverse).
            end = time.monotonic() + 0.3
            while time.monotonic() < end:
                car.command(0.0, -0.3, armed=True)
                time.sleep(0.02)
        car.neutral()
        print("outputs at neutral.")
    except KeyboardInterrupt:
        print("\nstopped by Ctrl+C")
    except OSError as e:
        print(f"\nIMU read failed ({e}) — stopping")
    except RuntimeError as e:
        print(f"\n{e}")
    finally:
        if car is not None:
            car.neutral()
        if driver is not None:
            os.killpg(driver.pid, signal.SIGINT)
            try:
                driver.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(driver.pid, signal.SIGKILL)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
