#!/usr/bin/env python3
"""Drive straight ahead slowly and check that the safety gate stops the truck before an obstacle.

Nav2's planner is NOT used: this sends a constant forward speed into the gate (/nav/cmd_vel,
which Nav2 also uses - do not run a Nav2 goal at the same time). The gate cuts it when the swept
strip ahead holds an obstacle within its stopping distance. Needs the stack running with the
real DAC (ros2 launch truck_hw real.launch.py).

    python3 nav2_ws/obstacle_stop_test.py               # 0.15 m/s, at most 20 s
    python3 nav2_ws/obstacle_stop_test.py --speed 0.1

Stops and DISARMS at the end, on Ctrl+C, after --time s, or once the gate has held a stop for 2 s.
If this script dies, the gate stops the truck on its own after 0.5 s without commands.
"""
import argparse
import json
import math
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from std_msgs.msg import String
from std_srvs.srv import SetBool

sys.path.insert(0, __file__.rsplit('/', 1)[0] + '/src/truck_sim')
from truck_sim.config_tools import load_config, lidar_mount  # noqa: E402

CFG = __file__.rsplit('/', 1)[0] + '/src/truck_hw/config/truck_real.yaml'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--speed', type=float, default=0.15)
    ap.add_argument('--time', type=float, default=20.0)
    args = ap.parse_args()
    cfg = load_config(CFG, full_res=True)
    t_mount, r_mount = lidar_mount(cfg)
    bumper = cfg['body']['length'] - cfg['body']['rear_overhang']
    min_h = float(cfg.get('costmap', {}).get('min_obstacle_height', 0.07))

    rclpy.init()
    node = Node('obstacle_stop_test')
    st = {'status': None, 'odom': None, 'cloud': None}
    node.create_subscription(String, '/nav/safety_status',
                             lambda m: st.__setitem__('status', json.loads(m.data)), 10)
    node.create_subscription(Odometry, '/odometry/filtered', lambda m: st.__setitem__('odom', m), 10)
    node.create_subscription(PointCloud2, '/lidar/points', lambda m: st.__setitem__('cloud', m),
                             qos_profile_sensor_data)
    pub = node.create_publisher(Twist, '/nav/cmd_vel', 10)
    arm = node.create_client(SetBool, '/nav/arm')

    def spin(seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.02)

    def ahead():
        """Distance from the bumper to the nearest obstacle in the truck's path (m), or None."""
        m = st['cloud']
        if m is None:
            return None
        a = pc2.read_points(m, field_names=('x', 'y', 'z'), skip_nans=True)
        p = np.stack([a['x'], a['y'], a['z']], 1).astype(float) @ r_mount.T + t_mount
        hw = cfg['body']['width'] / 2 + 0.05
        o = p[(p[:, 2] > min_h) & (p[:, 2] < 0.6) & (np.abs(p[:, 1]) < hw) & (p[:, 0] > bumper)]
        return float(o[:, 0].min() - bumper) if len(o) >= 5 else None

    def pos():
        q = st['odom'].pose.pose.position
        return q.x, q.y

    def call_arm(value):
        if not arm.wait_for_service(timeout_sec=3):
            return False, 'arm service not available'
        fut = arm.call_async(SetBool.Request(data=value))
        rclpy.spin_until_future_complete(node, fut, timeout_sec=3)
        r = fut.result()
        return (r.success, r.message) if r else (False, 'no response')

    # A new ROS program needs a moment to discover the stack; the first LiDAR cloud took 0.8 s+.
    end = time.time() + 10.0
    while time.time() < end and not (st['status'] and st['odom'] and st['cloud']):
        spin(0.1)
    missing = [k for k, name in (('status', 'gate status /nav/safety_status'),
                                 ('odom', 'odometry /odometry/filtered'),
                                 ('cloud', 'LiDAR /lidar/points')) if not st[k] for k in [name]]
    if missing:
        sys.exit(f'Nothing received after 10 s from: {", ".join(missing)}. Is the stack running?')
    d0 = ahead()
    start = pos()
    print(f"obstacle ahead of the bumper at start: {'none seen' if d0 is None else f'{d0:.2f} m'}")
    ok, msg = call_arm(True)
    print(f'arm: {ok} {msg}')
    if not ok:
        sys.exit(1)
    t0 = time.time()
    stopped_since = None
    reason_end = 'time limit'
    try:
        last = 0
        while time.time() - t0 < args.time:
            cmd = Twist()
            cmd.linear.x = args.speed
            pub.publish(cmd)
            spin(0.1)
            s = st['status'] or {}
            if not s.get('armed', False):
                reason_end = f"gate disarmed itself: {s.get('reason')} {s.get('note', '')}"
                break
            out_v = float(s.get('out_v', 0.0))
            if out_v <= 1e-3 and time.time() - t0 > 1.0:
                stopped_since = stopped_since or time.time()
                if time.time() - stopped_since > 2.0:
                    reason_end = f"gate holding a stop: {s.get('reason')} {s.get('note', '')}"
                    break
            else:
                stopped_since = None
            if time.time() - last > 0.5:
                last = time.time()
                d = ahead()
                moved = math.dist(start, pos())
                print(f"{time.time() - t0:5.1f}s moved {moved:5.2f} m  speed {float(s.get('speed', 0)):+.2f} m/s  "
                      f"gate out {out_v:.2f} m/s ({s.get('reason')})  obstacle "
                      f"{'-' if d is None else f'{d:.2f} m'}", flush=True)
    except KeyboardInterrupt:
        reason_end = 'Ctrl+C'
    finally:
        for _ in range(5):
            pub.publish(Twist())
            spin(0.05)
        ok, msg = call_arm(False)
        print(f'STOP ({reason_end}). disarm: {ok} {msg}')
        spin(2.0)   # let it coast to rest
        d1 = ahead()
        print(f"moved {math.dist(start, pos()):.2f} m in total; obstacle ahead of the bumper now: "
              f"{'none seen' if d1 is None else f'{d1:.2f} m'}")
        rclpy.shutdown()


if __name__ == '__main__':
    main()
