#!/usr/bin/env python3
"""Ask Nav2 for a path from where the truck is to a point ahead of it, and draw it. Nothing moves.

Needs the stack running (ros2 launch truck_hw real.launch.py backend:=mock).

    python3 nav2_ws/plan_preview.py            # goal 2.0 m straight ahead of the truck
    python3 nav2_ws/plan_preview.py 2.5 0.5    # 2.5 m ahead, 0.5 m to the left
    python3 nav2_ws/plan_preview.py 3 --clear  # forget remembered obstacles (people, setup) first
    python3 nav2_ws/plan_preview.py 2.0 --clear  # first forget remembered obstacles (after moving
                                                 # the truck by hand: your legs, old views)

Map legend (truck at the bottom facing UP):  T truck   G goal   * planned path
  # obstacle (lethal)   + too close for the truck's footprint   - cost   . free   (space) unknown
"""
import math
import sys
import time

import rclpy
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

CLEAR = '--clear' in sys.argv
ARGS = [a for a in sys.argv[1:] if a != '--clear']
AHEAD, LEFT = (float(ARGS[0]) if len(ARGS) > 0 else 2.0,
               float(ARGS[1]) if len(ARGS) > 1 else 0.0)
CELL = 0.1                 # m per character
VIEW_X = (-0.5, AHEAD + 1.0)   # metres along the truck's heading
VIEW_Y = 1.5               # metres either side


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    rclpy.init()
    node = Node('plan_preview')
    got = {}
    if CLEAR:
        from nav2_msgs.srv import ClearEntireCostmap
        for name in ('/global_costmap/clear_entirely_global_costmap',
                     '/local_costmap/clear_entirely_local_costmap'):
            cli = node.create_client(ClearEntireCostmap, name)
            if cli.wait_for_service(timeout_sec=5):
                rclpy.spin_until_future_complete(node, cli.call_async(ClearEntireCostmap.Request()),
                                                 timeout_sec=5)
        print('Cleared remembered obstacles; looking again for 2 s...', flush=True)
        end = time.time() + 2.0
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
    if CLEAR:
        from nav2_msgs.srv import ClearEntireCostmap
        for name in ('/global_costmap/clear_entirely_global_costmap',
                     '/local_costmap/clear_entirely_local_costmap'):
            cli = node.create_client(ClearEntireCostmap, name)
            if cli.wait_for_service(timeout_sec=5):
                rclpy.spin_until_future_complete(node, cli.call_async(ClearEntireCostmap.Request()),
                                                 timeout_sec=5)
        print('Cleared remembered obstacles; letting the LiDAR look for 2 s...')
        end = time.time() + 2.0
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
    node.create_subscription(Odometry, '/odometry/filtered', lambda m: got.__setitem__('odom', m), 10)
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(OccupancyGrid, '/global_costmap/costmap',
                             lambda m: got.__setitem__('cost', m), qos)
    end = time.time() + 10
    while ('odom' not in got or 'cost' not in got) and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
    if 'odom' not in got or 'cost' not in got:
        sys.exit('No /odometry/filtered or /global_costmap/costmap: is the stack running?')

    pose = got['odom'].pose.pose
    tx, ty, th = pose.position.x, pose.position.y, yaw_of(pose.orientation)
    to_map = lambda f, l: (tx + f * math.cos(th) - l * math.sin(th),  # noqa: E731
                           ty + f * math.sin(th) + l * math.cos(th))
    gx, gy = to_map(AHEAD, LEFT)

    client = ActionClient(node, ComputePathToPose, 'compute_path_to_pose')
    if not client.wait_for_server(timeout_sec=5):
        sys.exit('Planner action server not available.')
    goal = ComputePathToPose.Goal()
    goal.goal.header.frame_id = 'map'
    goal.goal.pose.position.x, goal.goal.pose.position.y = gx, gy
    goal.goal.pose.orientation.z, goal.goal.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)
    goal.use_start = False                  # start = the truck's current pose
    t0 = time.time()
    path, used = [], None
    # Same order as the behaviour tree: forward-only first, then the reverse-capable planner
    # (only allowed to reverse when the stack runs with reverse:=true).
    for planner in ('GridBased', 'GridBasedReverse'):
        goal.planner_id = planner
        fut = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=10)
        handle = fut.result()
        if handle is None or not handle.accepted:
            continue
        res_fut = handle.get_result_async()
        rclpy.spin_until_future_complete(node, res_fut, timeout_sec=20)
        path = res_fut.result().result.path.poses if res_fut.result() else []
        if path:
            used = planner
            break
    dt = time.time() - t0

    # Latest costmap after planning
    end = time.time() + 1.0
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    cm = got['cost']
    info = cm.info

    def cost_at(mx, my):
        i = int((mx - info.origin.position.x) / info.resolution)
        j = int((my - info.origin.position.y) / info.resolution)
        if 0 <= i < info.width and 0 <= j < info.height:
            return cm.data[j * info.width + i]
        return None

    # path in the truck frame -> set of characters
    def to_truck(mx, my):
        dx, dy = mx - tx, my - ty
        return dx * math.cos(th) + dy * math.sin(th), -dx * math.sin(th) + dy * math.cos(th)

    path_cells = set()
    max_side = 0.0
    for ps in path:
        f, l = to_truck(ps.pose.position.x, ps.pose.position.y)
        path_cells.add((round(f / CELL), round(l / CELL)))
        max_side = max(max_side, abs(l))

    rows = []
    for fi in range(round(VIEW_X[1] / CELL), round(VIEW_X[0] / CELL) - 1, -1):
        row = ''
        for li in range(round(VIEW_Y / CELL), -round(VIEW_Y / CELL) - 1, -1):   # left on the left
            f, l = fi * CELL, li * CELL
            if (fi, li) == (0, 0):
                ch = 'T'
            elif (fi, li) == (round(AHEAD / CELL), round(LEFT / CELL)):
                ch = 'G'
            elif (fi, li) in path_cells:
                ch = '*'
            else:
                c = cost_at(*to_map(f, l))
                # /global_costmap/costmap is an OccupancyGrid: 100 lethal, 99 inscribed, 1-98 cost, -1 unknown
                ch = (' ' if c is None or c < 0 else '#' if c >= 100 else '+' if c >= 99
                      else '-' if c >= 30 else '.')
            row += ch
        rows.append(f'{f:5.1f} m |{row}|')
    print('\n'.join(rows))
    print(' ' * 8 + f'left {VIEW_Y} m'.ljust(len(rows[0]) - 18) + f'right {VIEW_Y} m')
    if path:
        length = sum(math.dist((a.pose.position.x, a.pose.position.y), (b.pose.position.x, b.pose.position.y))
                     for a, b in zip(path, path[1:]))
        if used == 'GridBasedReverse':
            print('\n(forward-only planner found nothing: this path may include REVERSING, which is blind)')
        print(f'\nPath found in {dt:.1f} s: {length:.2f} m long, swings up to {max_side:.2f} m to the side '
              f'(straight line would be {math.hypot(AHEAD, LEFT):.2f} m).')
    else:
        print(f'\nNO PATH found ({dt:.1f} s): goal blocked, outside the planning area, or no way around.')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
