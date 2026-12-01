"""Truck simulation + Nav2 + arming gate + Gazebo click bridge. Starts DISARMED.

Default localization:=sensors (VGICP LiDAR odometry on the D1R + BNO055 EKF). Nothing from the simulator's
true state reaches localization, Nav2, the costmaps, the gate or the click bridge; check with
`ros2 run truck_sim check_no_cheat`. localization:=ground_truth is a CHEATING comparison baseline.

Normally started through nav2_ws/truck_nav_run.sh. Accepts every truck.launch.py argument
(lidar_full_res, payload_mass, world_config, obstacles, ...) and passes it on.
"""
import math
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from truck_sim.config_tools import load_config
from truck_sim.geometry import truck_outline, write_arena_map

PASS_THROUGH = ['config', 'world_config', 'obstacles', 'gui', 'lidar_full_res', 'payload_mass',
                'lidar_pitch_deg', 'lidar_imu', 'localization']
NAV2_NODES = [('nav2_map_server', 'map_server'), ('nav2_planner', 'planner_server'),
              ('nav2_controller', 'controller_server'), ('nav2_bt_navigator', 'bt_navigator'),
              ('nav2_waypoint_follower', 'waypoint_follower'), ('nav2_behaviors', 'behavior_server')]
ODOM_TOPIC = {'ground_truth': '/ground_truth/odom', 'sensors': '/odometry/filtered'}


def launch_setup(context):
    share = get_package_share_directory('truck_sim')
    value = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    out_dir = tempfile.mkdtemp(prefix='truck_nav_')
    params = value('nav2_params')
    localization = value('localization')
    odom_topic = ODOM_TOPIC[localization]

    pitch = value('lidar_pitch_deg').strip()
    cfg = load_config(value('config'), lidar_pitch_deg=float(pitch) if pitch else None)
    # The planning area comes from its own config, never from the simulated world file.
    with open(value('planning_area')) as stream:
        area = yaml.safe_load(stream)
    map_yaml = write_arena_map(area, out_dir)
    x_min, x_max, half_width = truck_outline(cfg)
    mount = cfg['lidar']['mount']

    actions = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'truck.launch.py')),
        launch_arguments={name: value(name) for name in PASS_THROUGH}.items())]

    # reverse:=true: Reeds-Shepp fallback planner (used when no forward path exists), RPP follows
    # reverse segments, the gate allows reverse.
    reverse = value('reverse').lower() == 'true'
    for package, name in NAV2_NODES:
        overrides = {'use_sim_time': True}
        if name == 'planner_server':
            overrides['GridBasedReverse.motion_model_for_search'] = 'REEDS_SHEPP' if reverse else 'DUBIN'
        if name == 'controller_server':
            overrides['FollowPathReverse.allow_reversing'] = reverse
        if name == 'map_server':
            overrides['yaml_filename'] = map_yaml
        if name in ('controller_server', 'bt_navigator'):
            overrides['odom_topic'] = odom_topic
        if name == 'bt_navigator':
            overrides['default_nav_to_pose_bt_xml'] = os.path.join(share, 'behavior_trees', 'to_pose.xml')
            overrides['default_nav_through_poses_bt_xml'] = os.path.join(
                share, 'behavior_trees', 'through_poses.xml')
        actions.append(Node(package=package, executable=name, name=name, output='log',
                            parameters=[params, overrides],
                            remappings=[('cmd_vel', '/nav/cmd_vel')]))
    actions.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                        name='lifecycle_manager_truck', output='screen', parameters=[{
                            'use_sim_time': True, 'autostart': True, 'bond_timeout': 10.0,
                            'node_names': [name for _, name in NAV2_NODES]}]))
    pad = 0.01
    actions.append(Node(package='truck_sim', executable='cmd_gate', name='truck_cmd_gate',
                        output='screen', parameters=[params, {
                            'use_sim_time': True,
                            'initially_armed': value('initially_armed').lower() == 'true',
                            **({} if reverse else {'max_reverse_speed': 0.0}),
                            'odom_topic': odom_topic,
                            'cmd_out': value('gate_cmd_out'),
                            # No LiDAR odometry in the ground-truth baseline.
                            'lidar_tracking_topic': '/lidar_odom/tracking' if localization == 'sensors' else '',
                            'footprint': [x_min - pad, x_max + pad, half_width + pad],
                            'lidar_half_fov_deg': max(abs(float(v)) for v in cfg['lidar']['horizontal_fov_deg']),
                            'mount_xyz': [float(mount['x']), float(mount['y']), float(mount['z'])],
                            'mount_rpy': [math.radians(mount[k]) for k in
                                          ('roll_deg', 'pitch_deg', 'yaw_deg')]}]))
    if value('click_goal').lower() == 'true':
        spawn = cfg['spawn']
        actions.append(Node(package='truck_sim', executable='click_goal', name='truck_click_goal',
                            output='screen', parameters=[{
                                'use_sim_time': True,
                                # Same convention as localization: map = the declared start pose.
                                'start_x': float(spawn['x']), 'start_y': float(spawn['y']),
                                'start_yaw': math.radians(float(spawn['yaw_deg'])),
                                'footprint': [x_min - pad, x_max + pad, half_width + pad],
                                'min_turning_radius': 0.40,
                                'reverse_planner_id': 'GridBasedReverse' if reverse else ''}]))
    if value('rviz').lower() == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', output='log',
                            arguments=['-d', os.path.join(share, 'rviz', 'navigation.rviz')],
                            parameters=[{'use_sim_time': True}]))
    if localization != 'sensors':
        print('[truck_nav] WARNING: localization:=ground_truth uses the SIMULATOR POSE (cheating). '
              'Comparison baseline only.')
    print(f'[truck_nav] reverse={reverse}')
    print(f'[truck_nav] localization={localization} (odom {odom_topic}); arena map {map_yaml}; '
          f'DISARMED until /nav/arm')
    return actions


def generate_launch_description():
    share = get_package_share_directory('truck_sim')
    cfg = os.path.join(share, 'config')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=os.path.join(cfg, 'truck.yaml')),
        # Indoor room (walls + the course). LiDAR-only localization needs something other than
        # floor in view; the open world.yaml leaves the forward-only D1R blind in many headings.
        DeclareLaunchArgument('world_config', default_value=os.path.join(cfg, 'world_room.yaml')),
        DeclareLaunchArgument('nav2_params', default_value=os.path.join(cfg, 'nav2.yaml')),
        DeclareLaunchArgument('planning_area', default_value=os.path.join(cfg, 'planning_area.yaml'),
                              description='Geofence for the global map, in the map frame'),
        DeclareLaunchArgument('reverse', default_value='true',
                              description='Allow reversing (Reeds-Shepp planning, RPP reverse, gate '
                                          'reverse up to 0.15 m/s; blind: no LiDAR behind). '
                                          'false = forward only (Dubins)'),
        DeclareLaunchArgument('click_goal', default_value='true',
                              description='Start the Gazebo click-to-navigate bridge'),
        DeclareLaunchArgument('obstacles', default_value='true'),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('lidar_full_res', default_value='true'),
        DeclareLaunchArgument('payload_mass', default_value=''),
        DeclareLaunchArgument('lidar_pitch_deg', default_value=''),
        DeclareLaunchArgument('lidar_imu', default_value=''),
        DeclareLaunchArgument('localization', default_value='sensors',
                              description='sensors (LiDAR + BNO055) or ground_truth (CHEAT baseline)'),
        DeclareLaunchArgument('initially_armed', default_value='false'),
        DeclareLaunchArgument('gate_cmd_out', default_value='/cmd_vel',
                              description='Gate output; /gate/cmd_vel to test truck_hw in the loop'),
        OpaqueFunction(function=launch_setup),
    ])
