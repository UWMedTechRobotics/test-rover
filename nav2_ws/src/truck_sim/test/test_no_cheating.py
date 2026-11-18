"""Static anti-cheating checks (no ROS graph needed). The live counterpart is check_no_cheat.

Fails if any navigation input (Nav2 params, EKF, LiDAR odometry, gate, click bridge) names a
simulator-only topic, if the default launch mode is not sensors-only, or if the navigation map
is built from the simulated world file.
"""
import ast
import os
import re

import yaml

from truck_sim.check_no_cheat import bad_tf_publishers, forbidden_subscriptions, is_forbidden

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG = os.path.join(PKG, 'config')
# Modules on the navigation path. pose_error and mission are measurement tools (allowed).
NAV_MODULES = ['cmd_gate', 'lidar_odometry', 'gicp_odometry', 'bno055_conditioner', 'cloud_filter', 'click_goal',
               'click_geometry', 'core', 'waypoints']


def all_strings(node):
    if isinstance(node, dict):
        for k, v in node.items():
            yield from all_strings(k)
            yield from all_strings(v)
    elif isinstance(node, list):
        for v in node:
            yield from all_strings(v)
    elif isinstance(node, str):
        yield node


def topics_in(text):
    return re.findall(r'(?<![\w.])/[A-Za-z_][\w/]*', text)


def test_forbidden_topic_rules():
    for topic in ['/ground_truth/odom', '/odom', '/wheel/odom', '/world/truck_world/pose/info',
                  '/model/truck/pose', '/truck/odometry']:
        assert is_forbidden(topic), topic
    for topic in ['/lidar/points', '/bno055/imu', '/odometry/filtered', '/lidar_odom',
                  '/nav/cmd_vel', '/global_costmap/costmap', '/tf']:
        assert not is_forbidden(topic), topic


def test_nav_configs_use_no_sim_topics():
    for name in ['nav2.yaml', 'ekf.yaml', 'lidar_odometry.yaml']:
        with open(os.path.join(CONFIG, name)) as stream:
            values = list(all_strings(yaml.safe_load(stream)))
        bad = [v for v in values if v.startswith('/') and is_forbidden(v)]
        assert not bad, f'{name}: {bad}'


def test_nav2_and_gate_odometry_is_the_ekf():
    with open(os.path.join(CONFIG, 'nav2.yaml')) as stream:
        params = yaml.safe_load(stream)
    assert params['controller_server']['ros__parameters']['odom_topic'] == '/odometry/filtered'
    assert params['bt_navigator']['ros__parameters']['odom_topic'] == '/odometry/filtered'
    with open(os.path.join(CONFIG, 'ekf.yaml')) as stream:
        ekf = yaml.safe_load(stream)['ekf_filter_node']['ros__parameters']
    sources = {k: v for k, v in ekf.items() if re.fullmatch(r'(odom|imu|pose|twist)\d+', k)}
    assert sources == {'odom0': '/lidar_odom', 'imu0': '/bno055/imu'}


def test_nav_modules_name_no_sim_topics():
    for module in NAV_MODULES:
        path = os.path.join(PKG, 'truck_sim', module + '.py')
        tree = ast.parse(open(path).read())
        strings = [n.value for n in ast.walk(tree)
                   if isinstance(n, ast.Constant) and isinstance(n.value, str)]
        bad = [t for s in strings for t in topics_in(s) if is_forbidden(t)]
        assert not bad, f'{module}: {bad}'


def test_default_launch_is_sensors_only():
    for name in ['navigation.launch.py', 'truck.launch.py']:
        text = open(os.path.join(PKG, 'launch', name)).read()
        match = re.search(r"DeclareLaunchArgument\('localization', default_value='(\w+)'", text)
        assert match and match.group(1) == 'sensors', name


def test_navigation_map_is_not_built_from_world_file():
    text = open(os.path.join(PKG, 'launch', 'navigation.launch.py')).read()
    call = re.search(r'write_arena_map\((\w+)', text)
    assert call and call.group(1) == 'area'
    assert "open(value('planning_area'))" in text
    assert "open(value('world_config'))" not in text
    for name in ['world.yaml', 'world_room.yaml', 'world_box_test.yaml', 'world_featureless.yaml']:
        with open(os.path.join(CONFIG, name)) as stream:
            assert 'arena' not in yaml.safe_load(stream), name


def test_wheel_odometry_is_not_bridged():
    with open(os.path.join(CONFIG, 'bridge.yaml')) as stream:
        entries = yaml.safe_load(stream)
    ros_topics = {e['ros_topic_name'] for e in entries}
    assert '/wheel/odom' not in ros_topics and '/odom' not in ros_topics
    assert not any(e['gz_topic_name'] == '/truck/odometry' for e in entries)
    assert not any('tf' in e['ros_topic_name'] for e in entries)


def test_graph_rules():
    subs = {'controller_server': ['/odometry/filtered', '/lidar/points'],
            'truck_cmd_gate': ['/ground_truth/odom'],
            'pose_error': ['/ground_truth/odom'],
            'ekf_filter_node': ['/odom']}
    assert forbidden_subscriptions(subs) == [('ekf_filter_node', '/odom'),
                                             ('truck_cmd_gate', '/ground_truth/odom')]
    pubs = {'/tf': ['ekf_filter_node', 'ground_truth_localization'],
            '/tf_static': ['static_transform_publisher_CAbej21yEgzFsK3c', 'robot_state_publisher']}
    assert bad_tf_publishers(pubs) == [('/tf', 'ground_truth_localization')]
