"""Record estimated pose vs ground truth during a drive; report position and heading error.

    ros2 run truck_sim pose_error [--estimate /odometry/filtered] [--duration 120] [--json out.json]

Drive (teleop or Nav2) while it runs; Ctrl+C or --duration ends it. Both tracks are aligned at
their first sample, so the numbers are drift since the start, independent of where the truck
spawned. Also reports final error as a percentage of the distance driven.
"""
import argparse
import json
import math
import time

import rclpy
from nav_msgs.msg import Odometry

from .sensor_models import relative_errors


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--estimate', default='/odometry/filtered')
    parser.add_argument('--truth', default='/ground_truth/odom')
    parser.add_argument('--duration', type=float, default=0.0, help='wall seconds; 0 = until Ctrl+C')
    parser.add_argument('--json', help='write the report and tracks here')
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = rclpy.create_node('pose_error', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    latest = {}
    pairs = []

    def store(key):
        def callback(msg):
            p = msg.pose.pose
            latest[key] = (p.position.x, p.position.y, yaw_of(p.orientation))
            if key == 'truth' and 'estimate' in latest:
                pairs.append((latest['truth'], latest['estimate']))
        return callback

    node.create_subscription(Odometry, args.truth, store('truth'), 50)
    node.create_subscription(Odometry, args.estimate, store('estimate'), 50)
    print(f'Recording {args.estimate} vs {args.truth}; drive now, Ctrl+C to finish', flush=True)
    start = time.monotonic()
    try:
        while rclpy.ok() and (not args.duration or time.monotonic() - start < args.duration):
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    report = {'samples': len(pairs)}
    if len(pairs) > 1:
        truth, estimate = [p[0] for p in pairs], [p[1] for p in pairs]
        errors = relative_errors(truth, estimate)
        pos, hdg = [e[0] for e in errors], [math.degrees(e[1]) for e in errors]
        distance = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(truth, truth[1:]))
        report.update(distance_m=round(distance, 2),
                      mean_position_error_m=round(sum(pos) / len(pos), 3),
                      max_position_error_m=round(max(pos), 3),
                      final_position_error_m=round(pos[-1], 3),
                      final_error_percent_of_distance=round(100 * pos[-1] / distance, 1) if distance > 0.05 else None,
                      mean_heading_error_deg=round(sum(hdg) / len(hdg), 2),
                      max_heading_error_deg=round(max(hdg), 2))
    print('POSE ERROR ' + json.dumps(report), flush=True)
    if args.json:
        report['truth'] = [[round(v, 3) for v in p[0]] for p in pairs[::10]]
        report['estimate'] = [[round(v, 3) for v in p[1]] for p in pairs[::10]]
        with open(args.json, 'w') as stream:
            json.dump(report, stream)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
