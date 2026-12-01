"""Real truck on the Orange Pi: sensors + localization + Nav2 + arming gate + pot driver. No simulator.

    ros2 launch truck_hw real.launch.py                 # backend from truck_hw.yaml
    ros2 launch truck_hw real.launch.py backend:=mock   # everything except moving the truck

Starts the Seyond driver too (source its workspace first; start_lidar:=false without it). DISARMED.
"""
import math
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro
import yaml

from truck_hw.config import without_sim_time
from truck_sim.config_tools import load_config, self_filter_box
from truck_sim.geometry import truck_outline, write_arena_map

NAV2_NODES = [('nav2_map_server', 'map_server'), ('nav2_planner', 'planner_server'),
              ('nav2_controller', 'controller_server'), ('nav2_bt_navigator', 'bt_navigator'),
              ('nav2_waypoint_follower', 'waypoint_follower'), ('nav2_behaviors', 'behavior_server')]


def launch_setup(context):
    value = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    sim = get_package_share_directory('truck_sim')
    out_dir = tempfile.mkdtemp(prefix='truck_real_')

    def real_yaml(name, path):
        out = os.path.join(out_dir, name)
        with open(path) as src, open(out, 'w') as dst:
            yaml.safe_dump(without_sim_time(yaml.safe_load(src)), dst, sort_keys=False)
        return out

    nav2 = real_yaml('nav2.yaml', value('nav2_params'))
    ekf = real_yaml('ekf.yaml', os.path.join(sim, 'config', 'ekf.yaml'))
    cfg = load_config(value('config'), full_res=True)
    with open(value('hw_config')) as stream:
        hw = yaml.safe_load(stream)
    with open(value('planning_area')) as stream:
        map_yaml = write_arena_map(yaml.safe_load(stream), out_dir)
    merged = os.path.join(out_dir, 'truck.yaml')
    with open(merged, 'w') as stream:
        yaml.safe_dump(cfg, stream)
    urdf = xacro.process_file(os.path.join(sim, 'urdf', 'truck.urdf.xacro'),
                              mappings={'config': merged}).toxml()

    m = cfg['lidar']['mount']
    mount = {'mount_xyz': [float(m[k]) for k in 'xyz'],
             'mount_rpy': [math.radians(m[k]) for k in ('roll_deg', 'pitch_deg', 'yaw_deg')]}
    box_min, box_max = self_filter_box(cfg)
    x_min, x_max, half_width = truck_outline(cfg)
    pad = 0.01
    imu, lidar = hw['imu'], hw['lidar']
    reverse = value('reverse').lower() == 'true'

    actions = [
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='log',
             parameters=[{'robot_description': urdf}]),
        Node(package='tf2_ros', executable='static_transform_publisher', output='log',
             arguments=['--frame-id', 'map', '--child-frame-id', 'odom']),
        Node(package='bno055', executable='bno055', name='bno055', output='screen',
             condition=IfCondition(LaunchConfiguration('start_imu')),
             parameters=[{'ros_topic_prefix': 'bno055/', 'frame_id': cfg['bno055']['frame_id'],
                          'connection_type': imu['connection_type'], 'uart_port': imu['uart_port'],
                          'i2c_bus': int(imu['i2c_bus']), 'i2c_addr': int(imu['i2c_addr']),
                          'operation_mode': int(imu['operation_mode']),
                          'data_query_frequency': int(imu['rate'])}]),
        Node(package='seyond', executable='seyond_node', output='screen',
             condition=IfCondition(LaunchConfiguration('start_lidar')),
             parameters=[{'config_path': value('seyond_config')}]),
        Node(package='truck_hw', executable='lidar_adapter', output='screen',
             parameters=[{'input_topic': lidar['input_topic'], 'axes': lidar['axes'],
                          'restamp': bool(lidar['restamp'])}]),
        Node(package='truck_sim', executable='cloud_filter', output='screen',
             parameters=[{'enabled': bool(cfg['self_filter']['enabled']), **mount,
                          'box_min': box_min.tolist(), 'box_max': box_max.tolist()}]),
        Node(package='truck_sim', executable='lidar_odometry', output='screen',
             parameters=[os.path.join(sim, 'config', 'lidar_odometry.yaml'), mount]),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             output='log', parameters=[ekf, {'imu0': cfg['bno055']['imu_topic']}]),
    ]
    for package, name in NAV2_NODES:
        overrides = {}
        if name == 'planner_server':
            overrides['GridBasedReverse.motion_model_for_search'] = 'REEDS_SHEPP' if reverse else 'DUBIN'
        if name == 'controller_server':
            overrides['FollowPathReverse.allow_reversing'] = reverse
        if name == 'map_server':
            overrides['yaml_filename'] = map_yaml
        if name in ('controller_server', 'bt_navigator'):
            overrides['odom_topic'] = '/odometry/filtered'
        if name == 'bt_navigator':
            for key, file in (('default_nav_to_pose_bt_xml', 'to_pose.xml'),
                              ('default_nav_through_poses_bt_xml', 'through_poses.xml')):
                overrides[key] = os.path.join(sim, 'behavior_trees', file)
        actions.append(Node(package=package, executable=name, name=name, output='log',
                            parameters=[nav2, overrides], remappings=[('cmd_vel', '/nav/cmd_vel')]))
    actions += [
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_truck', output='screen', parameters=[{
                 'autostart': True, 'bond_timeout': 10.0,
                 'node_names': [name for _, name in NAV2_NODES]}]),
        Node(package='truck_sim', executable='cmd_gate', name='truck_cmd_gate', output='screen',
             parameters=[nav2, {
                 **mount, 'initially_armed': False, 'odom_topic': '/odometry/filtered',
                 'max_speed': float(value('max_speed')),
                 **({} if reverse else {'max_reverse_speed': 0.0}),
                 'lidar_tracking_topic': '/lidar_odom/tracking',
                 'footprint': [x_min - pad, x_max + pad, half_width + pad],
                 'lidar_half_fov_deg': max(abs(float(v)) for v in cfg['lidar']['horizontal_fov_deg'])}]),
        Node(package='truck_hw', executable='pot_driver', output='screen',
             parameters=[{'config': value('hw_config'), 'backend': value('backend'),
                          'wheelbase': float(cfg['wheels']['wheelbase']),
                          'max_steering_deg': float(cfg['steering']['max_angle_deg'])}]),
    ]
    return actions


def generate_launch_description():
    sim = os.path.join(get_package_share_directory('truck_sim'), 'config')
    hw = os.path.join(get_package_share_directory('truck_hw'), 'config')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=os.path.join(sim, 'truck.yaml')),
        DeclareLaunchArgument('hw_config', default_value=os.path.join(hw, 'truck_hw.yaml')),
        DeclareLaunchArgument('nav2_params', default_value=os.path.join(sim, 'nav2.yaml')),
        DeclareLaunchArgument('planning_area', default_value=os.path.join(sim, 'planning_area.yaml')),
        DeclareLaunchArgument('backend', default_value='', description='Override dac.backend, e.g. mock'),
        DeclareLaunchArgument('start_imu', default_value='true'),
        DeclareLaunchArgument('start_lidar', default_value='true'),
        DeclareLaunchArgument('seyond_config', default_value=os.path.join(hw, 'seyond.yaml')),
        DeclareLaunchArgument('max_speed', default_value='0.3', description='Gate speed cap, m/s'),
        # Reversing is blind (no LiDAR behind) and the remote's reverse behaviour is unmeasured.
        DeclareLaunchArgument('reverse', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])
