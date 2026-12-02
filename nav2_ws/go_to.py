#!/usr/bin/env python3
"""Drive to a point relative to where the truck is now, with Nav2 (plans around obstacles).

Needs the stack running with the real DAC (ros2 launch truck_hw real.launch.py).

    python3 nav2_ws/go_to.py 3.0          # 3 m straight ahead
    python3 nav2_ws/go_to.py 3.0 0.5      # 3 m ahead, 0.5 m to the left (negative = right)

First forgets remembered obstacles (trails of people setting up; --keep-memory to skip), lets the
LiDAR look again for 2 s, then draws the planned path (nothing moves). Stand BEHIND the truck. If there is no path it stops there. Otherwise it
arms the gate, sends the goal and reports progress. It cancels the goal and DISARMS when the goal
ends, after --time s, or on Ctrl+C.

If this script is KILLED (not Ctrl+C), Nav2 keeps the goal and the gate stays armed: the truck
carries on to the goal. Emergency stop from any terminal on the Pi:
    ros2 service call /nav/arm std_srvs/srv/SetBool '{data: false}'
or switch off the truck / remote.
"""
import argparse
import json
import math
import os
import subprocess
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool

HERE = os.path.dirname(os.path.abspath(__file__))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('ahead', type=float)
    ap.add_argument('left', type=float, nargs='?', default=0.0)
    ap.add_argument('--time', type=float, default=60.0)
    ap.add_argument('--no-preview', action='store_true')
    ap.add_argument('--keep-memory', action='store_true',
                    help="don't clear remembered obstacles before planning (default: clear them)")
    args = ap.parse_args()

    if not args.no_preview:
        out = subprocess.run([sys.executable, os.path.join(HERE, 'plan_preview.py'),
                              str(args.ahead), str(args.left)] + ([] if args.keep_memory else ['--clear']),
                             capture_output=True, text=True)
        print(out.stdout.rstrip())
        if 'Path found' not in out.stdout:
            sys.exit('No path: not driving. Move the goal or the truck.')
        if input('Drive this path? [y/N] ').strip().lower() != 'y':
            sys.exit('Not driving.')

    rclpy.init()
    node = Node('go_to')
    st = {'odom': None, 'status': {}, 'feedback': None}
    node.create_subscription(Odometry, '/odometry/filtered', lambda m: st.__setitem__('odom', m), 10)
    node.create_subscription(String, '/nav/safety_status',
                             lambda m: st.__setitem__('status', json.loads(m.data)), 10)
    arm = node.create_client(SetBool, '/nav/arm')
    nav = ActionClient(node, NavigateToPose, 'navigate_to_pose')

    def call_arm(value):
        if not arm.wait_for_service(timeout_sec=3):
            return False, 'arm service not available'
        fut = arm.call_async(SetBool.Request(data=value))
        rclpy.spin_until_future_complete(node, fut, timeout_sec=3)
        r = fut.result()
        return (r.success, r.message) if r else (False, 'no response')

    end = time.time() + 10
    while st['odom'] is None and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if st['odom'] is None or not nav.wait_for_server(timeout_sec=5):
        sys.exit('No odometry or Nav2: is the stack running?')
    p = st['odom'].pose.pose
    th = yaw_of(p.orientation)
    gx = p.position.x + args.ahead * math.cos(th) - args.left * math.sin(th)
    gy = p.position.y + args.ahead * math.sin(th) + args.left * math.cos(th)
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.pose.position.x, goal.pose.pose.position.y = gx, gy
    goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)

    ok, msg = call_arm(True)
    print(f'arm: {ok} {msg}')
    if not ok:
        sys.exit(1)
    handle = None
    result = 'time limit'
    try:
        fut = nav.send_goal_async(goal, feedback_callback=lambda f: st.__setitem__('feedback', f.feedback))
        rclpy.spin_until_future_complete(node, fut, timeout_sec=5)
        handle = fut.result()
        if handle is None or not handle.accepted:
            result = 'goal rejected by Nav2'
            return
        res_fut = handle.get_result_async()
        t0, last = time.time(), 0.0
        while time.time() - t0 < args.time:
            rclpy.spin_once(node, timeout_sec=0.1)
            if res_fut.done():
                code = res_fut.result().status
                result = {GoalStatus.STATUS_SUCCEEDED: 'ARRIVED', GoalStatus.STATUS_ABORTED: 'ABORTED by Nav2',
                          GoalStatus.STATUS_CANCELED: 'canceled'}.get(code, f'status {code}')
                break
            if time.time() - last > 0.5:
                last = time.time()
                s, f = st['status'], st['feedback']
                q = st['odom'].pose.pose.position
                left = math.hypot(gx - q.x, gy - q.y)
                print(f"{time.time() - t0:5.1f}s  to go {left:4.2f} m  speed {float(s.get('speed', 0)):+.2f}  "
                      f"gate {s.get('reason')}"
                      + (f"  recoveries {f.number_of_recoveries}" if f else ''), flush=True)
    except KeyboardInterrupt:
        result = 'Ctrl+C'
    finally:
        if handle is not None and result not in ('ARRIVED', 'ABORTED by Nav2', 'canceled'):
            cf = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cf, timeout_sec=3)
        ok, msg = call_arm(False)
        end = time.time() + 1.5
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        q = st['odom'].pose.pose.position
        print(f'RESULT: {result}. disarm: {ok} {msg}. Distance from goal: '
              f'{math.hypot(gx - q.x, gy - q.y):.2f} m')
        rclpy.shutdown()


if __name__ == '__main__':
    main()
