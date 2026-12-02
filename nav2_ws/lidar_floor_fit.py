#!/usr/bin/env python3
"""Measure the LiDAR mount (height, pitch, roll) from the floor. Nothing moves.

Park the truck on a flat floor with at least 2 m of open floor in front, then (stack or the
LiDAR driver running):
    cd ~/mtr-lidar-starter && source nav2_ws/truck_env.sh && python3 nav2_ws/lidar_floor_fit.py
Copy the printed values into nav2_ws/src/truck_hw/config/truck_real.yaml, lidar.mount.
"""
import math
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2

TOPIC = sys.argv[1] if len(sys.argv) > 1 else '/lidar/points_raw'   # lidar_link, X fwd Y left Z up
GUESS_HEIGHT = 0.19


def main():
    rclpy.init()
    node = Node('lidar_floor_fit')
    got = []
    node.create_subscription(PointCloud2, TOPIC, got.append, qos_profile_sensor_data)
    end = time.time() + 3.0
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not got:
        sys.exit(f'No clouds on {TOPIC}: is the LiDAR running?')
    p = np.concatenate([np.stack([a['x'], a['y'], a['z']], 1) for a in
                        (pc2.read_points(m, field_names=('x', 'y', 'z'), skip_nans=True)
                         for m in got[-10:])]).astype(float)
    q = p[(p[:, 0] > 0.4) & (p[:, 0] < 3.5) & (np.abs(p[:, 1]) < 1.5) &
          (np.abs(p[:, 2] + GUESS_HEIGHT) < 0.12)]
    c = np.array([0.0, 0.0, -GUESS_HEIGHT])            # z = c0*x + c1*y + c2
    for it in range(6):                                 # refit on ever tighter inliers
        r = q[:, 2] - (c[0] * q[:, 0] + c[1] * q[:, 1] + c[2])
        inl = q[np.abs(r) < (0.05 if it < 2 else 0.015)]
        if len(inl) < 500:
            sys.exit('Too little floor in view: point the truck at open, flat floor.')
        A = np.c_[inl[:, 0], inl[:, 1], np.ones(len(inl))]
        c, *_ = np.linalg.lstsq(A, inl[:, 2], rcond=None)
    scatter = (inl[:, 2] - A @ c).std()
    norm = math.sqrt(c[0] ** 2 + c[1] ** 2 + 1)
    # Floor rising ahead = nose down = +pitch (REP 103); floor rising to the left = -roll.
    print(f'{len(got)} scans, {len(inl)} floor points, scatter {scatter * 1000:.1f} mm, '
          f'floor seen {inl[:, 0].min():.1f}..{inl[:, 0].max():.1f} m ahead')
    print('lidar.mount for truck_real.yaml:')
    print(f'    z: {-c[2] / norm:.3f}')
    print(f'    roll_deg: {-math.degrees(math.atan(c[1])):.1f}')
    print(f'    pitch_deg: {math.degrees(math.atan(c[0])):.1f}')
    if scatter > 0.01:
        print('WARNING: scatter over 1 cm: floor not flat, or objects near the floor in view.')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
