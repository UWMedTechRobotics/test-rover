"""Live anti-cheating check: fails if simulator-only data can reach navigation.

    ros2 run truck_sim check_no_cheat            # while truck_nav_run.sh is running

Inspects the running ROS graph (no simulation access) and exits non-zero when:
  * any node other than the measurement tools subscribes to a forbidden topic (ground truth,
    Gazebo poses, wheel odometry /odom or /wheel/odom, Gazebo model/world state);
  * any node other than the allowed localization publishers publishes /tf or /tf_static
    (e.g. ground_truth_localization, or a bridged Gazebo TF);
  * a required sensor-only localization node is missing.
The pure rules are in `forbidden_subscriptions` / `bad_tf_publishers` (unit-tested).
"""
import argparse
import re
import sys
import time


FORBIDDEN_TOPICS = [
    r'^/ground_truth(/.*)?$',
    r'^/odom$', r'^/wheel/odom$',
    r'^/world/.*', r'^/model/.*', r'^/truck/.*',   # raw Gazebo names, if ever bridged
    r'.*/pose/info$', r'.*ground_truth.*', r'^/gazebo/.*',
]
# Measurement / infrastructure nodes allowed to see ground truth (they never publish to navigation).
MEASUREMENT_NODES = {'pose_error', 'truck_mission', 'truck_bridge', 'check_no_cheat'}
TF_PUBLISHERS = {
    '/tf': {'ekf_filter_node', 'robot_state_publisher'},
    '/tf_static': {'robot_state_publisher', 'static_transform_publisher'},
}
REQUIRED_NODES = {'ekf_filter_node', 'lidar_odometry', 'truck_cmd_gate', 'controller_server',
                  'planner_server', 'bt_navigator'}


def is_forbidden(topic):
    return any(re.match(pattern, topic) for pattern in FORBIDDEN_TOPICS)


def base_name(node_name):
    """static_transform_publisher_CAbej21yEgzFsK3c -> static_transform_publisher."""
    name = node_name.lstrip('/').split('/')[-1]
    if name.startswith('static_transform_publisher'):
        return 'static_transform_publisher'
    return re.sub(r'_\d+$', '', name)


def forbidden_subscriptions(subscriptions):
    """subscriptions: {node: [topic, ...]} -> [(node, topic)] that break the rule."""
    return sorted((node, topic) for node, topics in subscriptions.items()
                  if base_name(node) not in MEASUREMENT_NODES
                  for topic in topics if is_forbidden(topic))


def bad_tf_publishers(publishers):
    """publishers: {'/tf': [node, ...], '/tf_static': [...]} -> [(topic, node)] not allowed."""
    return sorted((topic, node) for topic, nodes in publishers.items() for node in nodes
                  if base_name(node) not in TF_PUBLISHERS[topic])


def scan(node):
    """One look at the ROS graph -> (node count, /tf publishers, failure lines)."""
    nodes = node.get_node_names_and_namespaces()
    subscriptions = {}
    for name, namespace in nodes:
        try:
            topics = node.get_subscriber_names_and_types_by_node(name, namespace)
        except Exception:  # node vanished during the scan
            continue
        subscriptions[name] = [topic for topic, _ in topics]
    publishers = {topic: [info.node_name for info in node.get_publishers_info_by_topic(topic)]
                  for topic in TF_PUBLISHERS}

    failures = [f'{n} subscribes to {t}' for n, t in forbidden_subscriptions(subscriptions)]
    failures += [f'{n} publishes {t}' for t, n in bad_tf_publishers(publishers)]
    present = {base_name(name) for name, _ in nodes}
    failures += [f'required sensor-only node {r} is not running'
                 for r in sorted(REQUIRED_NODES - present)]
    if 'ground_truth_localization' in present:
        failures.append('ground_truth_localization is running (simulator pose -> TF)')
    return len(nodes), sorted(set(publishers['/tf'])), failures


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--wait', type=float, default=3.0, help='graph discovery seconds')
    parser.add_argument('--timeout', type=float, default=15.0,
                        help='keep rescanning until PASS or this many seconds: right after launch '
                             'discovery is incomplete (nodes missing, _NODE_NAME_UNKNOWN_)')
    args, ros_args = parser.parse_known_args()
    import rclpy  # here, so the pure checks above import without ROS (unit tests)
    rclpy.init(args=ros_args)
    node = rclpy.create_node('check_no_cheat')
    start = time.monotonic()
    while True:
        end = time.monotonic() + args.wait
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        count, tf_publishers, failures = scan(node)
        if not failures or time.monotonic() - start >= args.timeout:
            break
        args.wait = 1.0

    print(f'check_no_cheat: {count} nodes, /tf publishers {tf_publishers}')
    for line in failures:
        print('CHEAT: ' + line)
    print('check_no_cheat: ' + ('FAIL' if failures else 'PASS (sensors only)'))
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(1 if failures else 0)


if __name__ == '__main__':
    main()
