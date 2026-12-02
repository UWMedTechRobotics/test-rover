"""Run a waypoint mission and score it against the simulator's ground truth.

    ros2 run truck_sim mission '[[x, y, yaw], ...]' [--arm] [--json out.json]

Records /ground_truth/odom for the whole run and reports: Nav2 result, time, path length, how
close the truck came to each waypoint, the smallest truck-to-obstacle gap (from the world
config geometry; 0 = contact = collision) and, if --estimate-topic is given, the localization
error of that odometry against ground truth. Exits non-zero unless every waypoint succeeded
without a collision.
"""
import argparse
import json
import math
import os
import sys
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from action_msgs.msg import GoalStatus
from nav_msgs.msg import Odometry
from std_srvs.srv import SetBool

from .geometry import clearance
from .waypoints import parse_points, send


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class Recorder:
    def __init__(self, node, cfg, world_cfg, points, estimate_topic):
        self.cfg, self.world, self.points = cfg, world_cfg, points
        self.track, self.estimate = [], None
        self.min_gap, self.min_gap_name = math.inf, None
        self.closest = [math.inf] * len(points)
        self.length, self.max_speed = 0.0, 0.0
        self.errors = []  # (position_error, heading_error) per ground-truth sample
        node.create_subscription(Odometry, '/ground_truth/odom', self.on_truth, 50)
        if estimate_topic:
            node.create_subscription(Odometry, estimate_topic, self.on_estimate, 50)

    def on_estimate(self, msg):
        p = msg.pose.pose
        self.estimate = (p.position.x, p.position.y, yaw_of(p.orientation))

    def on_truth(self, msg):
        p = msg.pose.pose
        x, y, yaw = p.position.x, p.position.y, yaw_of(p.orientation)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.track:
            self.length += math.hypot(x - self.track[-1][1], y - self.track[-1][2])
        self.track.append((t, x, y, yaw))
        self.max_speed = max(self.max_speed, math.hypot(msg.twist.twist.linear.x,
                                                        msg.twist.twist.linear.y))
        gap, name = clearance(self.cfg, self.world, x, y, yaw)
        if gap < self.min_gap:
            self.min_gap, self.min_gap_name = gap, name
        for i, (wx, wy, _) in enumerate(self.points):
            self.closest[i] = min(self.closest[i], math.hypot(x - wx, y - wy))
        if self.estimate is not None:
            ex, ey, eyaw = self.estimate
            self.errors.append((math.hypot(ex - x, ey - y), abs(wrap(eyaw - yaw))))


def arm(node, timeout):
    client = node.create_client(SetBool, '/nav/arm')
    if not client.wait_for_service(timeout_sec=timeout):
        raise RuntimeError('/nav/arm unavailable')
    deadline, message = time.monotonic() + timeout, ''
    while time.monotonic() < deadline:
        future = client.call_async(SetBool.Request(data=True))
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
        if future.result() and future.result().success:
            return
        message = future.result().message if future.result() else 'no response'
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
    raise RuntimeError(f'arming failed: {message}')


def disarm(node):
    client = node.create_client(SetBool, '/nav/arm')
    if client.wait_for_service(timeout_sec=2.0):
        future = client.call_async(SetBool.Request(data=False))
        rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)


def main():
    share = get_package_share_directory('truck_sim')
    parser = argparse.ArgumentParser()
    parser.add_argument('points', nargs='?', help='JSON [[x, y, yaw_radians], ...] in map')
    parser.add_argument('--file', help='YAML with a `waypoints:` list instead of points')
    parser.add_argument('--arm', action='store_true', help='call /nav/arm first (retries 60 s)')
    parser.add_argument('--timeout', type=float, default=300.0, help='wall seconds')
    parser.add_argument('--json', help='write the report here')
    parser.add_argument('--world-config', default=os.path.join(share, 'config', 'world_room.yaml'),
                        help='world the simulation runs (clearance scoring only); default = the '
                             'navigation launch default')
    parser.add_argument('--config', default=os.path.join(share, 'config', 'truck.yaml'))
    parser.add_argument('--estimate-topic', default='',
                        help='odometry to compare with ground truth, e.g. /odometry/filtered')
    args, ros_args = parser.parse_known_args()
    if args.file:
        with open(args.file) as stream:
            points = parse_points(json.dumps(yaml.safe_load(stream)['waypoints']))
    elif args.points:
        points = parse_points(args.points)
    else:
        parser.error('give points or --file')
    with open(args.config) as stream:
        cfg = yaml.safe_load(stream)
    with open(args.world_config) as stream:
        world_cfg = yaml.safe_load(stream)

    rclpy.init(args=ros_args)
    node = rclpy.create_node('truck_mission', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    rec = Recorder(node, cfg, world_cfg, points, args.estimate_topic)
    report = dict(points=points, success=False)
    code = 1
    try:
        end = time.monotonic() + 30
        while not rec.track and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.2)
        if not rec.track:
            raise RuntimeError('no /ground_truth/odom')
        if args.arm:
            arm(node, 60.0)
        start_sim, start_wall = rec.track[-1][0], time.monotonic()
        _, handle = send(node, points)
        print(f'MISSION started: {len(points)} waypoint(s)', flush=True)
        result = handle.get_result_async()
        while not result.done() and time.monotonic() - start_wall < args.timeout:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not result.done():
            handle.cancel_goal_async()
            report['status'] = 'TIMEOUT'
        else:
            res = result.result()
            report['status'] = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
                                GoalStatus.STATUS_ABORTED: 'ABORTED',
                                GoalStatus.STATUS_CANCELED: 'CANCELED'}.get(res.status, str(res.status))
            # error_code: Jazzy only (Humble's NavigateToPose result is empty).
            report['error_code'] = int(getattr(res.result, 'error_code', 0))
            # missed_waypoints: Jazzy WaypointStatus objects, Humble plain int32 indices.
            report['missed_waypoints'] = [int(getattr(m, 'index', m)) for m in
                                          getattr(res.result, 'missed_waypoints', [])]
        # Let the truck coast to rest before scoring the final position.
        end = time.monotonic() + 1.5
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        final = rec.track[-1]
        report.update(
            time_s=round(final[0] - start_sim, 1),
            path_length_m=round(rec.length, 2),
            max_speed_mps=round(rec.max_speed, 3),
            closest_to_waypoints_m=[round(d, 3) for d in rec.closest],
            final_pose=[round(final[1], 3), round(final[2], 3), round(final[3], 3)],
            min_clearance_m=None if not math.isfinite(rec.min_gap) else round(rec.min_gap, 3),
            closest_obstacle=rec.min_gap_name,
            collision=bool(rec.min_gap <= 0.0),
            max_abs_y_m=round(max(abs(p[2]) for p in rec.track), 3))
        if rec.errors:
            pos = [e[0] for e in rec.errors]
            hdg = [math.degrees(e[1]) for e in rec.errors]
            report.update(loc_mean_pos_err_m=round(sum(pos) / len(pos), 3),
                          loc_max_pos_err_m=round(max(pos), 3),
                          loc_mean_heading_err_deg=round(sum(hdg) / len(hdg), 2),
                          loc_max_heading_err_deg=round(max(hdg), 2))
        report['success'] = (report['status'] == 'SUCCEEDED' and not report.get('missed_waypoints')
                             and not report['collision'])
        code = 0 if report['success'] else 1
    except (RuntimeError, KeyboardInterrupt) as error:
        report['status'] = f'ERROR: {error}'
    finally:
        disarm(node)
        report['trajectory'] = [[round(v, 3) for v in p] for p in rec.track[::10]]
        summary = {k: v for k, v in report.items() if k != 'trajectory'}
        print('MISSION ' + ('PASS ' if report['success'] else 'FAIL ') + json.dumps(summary),
              flush=True)
        if args.json:
            with open(args.json, 'w') as stream:
                json.dump(report, stream, indent=1)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
