"""Jazzy NavigateToPose / FollowWaypoints client, coordinates in map metres (copied from the boat).

    ros2 run truck_sim waypoints '[[x, y, yaw_radians], ...]'

One point uses NavigateToPose, several use FollowWaypoints. Arm first: the gate starts disarmed.
Ctrl+C cancels the goal.
"""
import argparse
import json
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowWaypoints, NavigateToPose
from rclpy.action import ActionClient


def parse_points(text):
    points = json.loads(text)
    if (not isinstance(points, list) or not points
            or any(len(p) != 3 or not all(math.isfinite(float(x)) for x in p) for p in points)):
        raise ValueError('Expected one or more finite [x, y, yaw] triples')
    return [[float(x) for x in p] for p in points]


def make_pose(node, x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id, pose.header.stamp = 'map', node.get_clock().now().to_msg()
    pose.pose.position.x, pose.pose.position.y = x, y
    pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return pose


def send(node, points, timeout=30.0):
    """Send the goal; returns (client, goal_handle)."""
    single = len(points) == 1
    action_type = NavigateToPose if single else FollowWaypoints
    client = ActionClient(node, action_type, '/navigate_to_pose' if single else '/follow_waypoints')
    if not client.wait_for_server(timeout_sec=timeout):
        raise RuntimeError('Nav2 action server unavailable')
    goal = action_type.Goal()
    poses = [make_pose(node, *p) for p in points]
    if single:
        goal.pose = poses[0]
    else:
        goal.poses = poses
    future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, future)
    handle = future.result()
    if not handle or not handle.accepted:
        raise RuntimeError('Goal rejected')
    return client, handle


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('points', help='JSON [[x, y, yaw_radians], ...] in map')
    parser.add_argument('--real', action='store_true', help='real truck: no simulator clock')
    args, ros_args = parser.parse_known_args()
    points = parse_points(args.points)
    rclpy.init(args=ros_args)
    node = rclpy.create_node('truck_waypoint_client', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=not args.real)])
    _, handle = send(node, points)
    result = handle.get_result_async()
    try:
        while rclpy.ok() and not result.done():
            rclpy.spin_once(node, timeout_sec=0.2)
        if result.done():
            print(f'status={result.result().status} {result.result().result}', flush=True)
    except KeyboardInterrupt:
        cancel = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(node, cancel, timeout_sec=2.0)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
