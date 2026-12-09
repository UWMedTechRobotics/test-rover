"""Real truck on the Orange Pi: sensors + localization + Nav2 + arming gate + pot driver. No simulator.

    ros2 launch truck_hw real.launch.py                 # backend from truck_hw.yaml
    ros2 launch truck_hw real.launch.py backend:=mock   # everything except moving the truck
    ros2 launch truck_hw real.launch.py start_camera:=true   # also the Arducam camera (port 8081)
    ros2 launch truck_hw real.launch.py start_camera:=true start_yolo:=true   # + YOLO boxes (8082)

Two layers, so the browser page can stay up while driving starts and stops:
    part:=sensors   IMU, LiDAR, filters, browser view (sensors.launch.py: what runs at boot)
    part:=drive     localization, Nav2, gate, pot driver (drive.launch.py: the page's Start button)
    part:=all       both (default)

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

from truck_hw.calibration import Mount
from truck_hw.config import (ekf_for_humble, for_humble, turning_radius, with_controller, with_footprint, with_gate,
                             with_inflation_radius, with_rolling_global,
                             with_obstacle_topic, with_decaying_obstacles,
                             with_goal_yaw_tolerance,
                             with_min_obstacle_height, with_turning_radius, without_sim_time)
from truck_sim.config_tools import load_config, self_filter_box
from truck_sim.geometry import footprint_polygon, truck_outline, write_arena_map

NAV2_NODES = [('nav2_map_server', 'map_server'), ('nav2_planner', 'planner_server'),
              ('nav2_controller', 'controller_server'), ('nav2_bt_navigator', 'bt_navigator'),
              ('nav2_waypoint_follower', 'waypoint_follower'), ('nav2_behaviors', 'behavior_server')]


def launch_setup(context):
    value = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    sim = get_package_share_directory('truck_sim')
    out_dir = tempfile.mkdtemp(prefix='truck_real_')

    humble = os.environ.get('ROS_DISTRO') == 'humble'

    def real_yaml(name, path, adapt=lambda d: d):
        out = os.path.join(out_dir, name)
        with open(path) as src, open(out, 'w') as dst:
            yaml.safe_dump(adapt(without_sim_time(yaml.safe_load(src))), dst, sort_keys=False)
        return out

    cfg = load_config(value('config'), full_res=True)

    def adapt_nav2(params):
        # nav2.yaml carries the SIMULATED truck's footprint as a fixed string; use the real one.
        with_footprint(params, footprint_polygon(cfg))
        with_turning_radius(params, turning_radius(cfg['wheels']['wheelbase'],
                                                   cfg['steering']['max_angle_deg']))
        if cfg.get('costmap', {}).get('min_obstacle_height') is not None:
            with_min_obstacle_height(params, cfg['costmap']['min_obstacle_height'])
        with_gate(params, cfg.get('gate'))
        with_controller(params, cfg.get('controller'))
        if cfg.get('costmap', {}).get('global_rolling_size'):
            with_rolling_global(params, cfg['costmap']['global_rolling_size'])
        if cfg.get('goal', {}).get('yaw_tolerance') is not None:
            with_goal_yaw_tolerance(params, cfg['goal']['yaw_tolerance'])
        if cfg.get('costmap', {}).get('inflation_radius') is not None:
            with_inflation_radius(params, cfg['costmap']['inflation_radius'])
        if cfg.get('costmap', {}).get('obstacle_topic'):
            with_obstacle_topic(params, cfg['costmap']['obstacle_topic'])
        decay = cfg.get('costmap', {}).get('decay')
        if decay:   # Spatio-Temporal Voxel Layer: obstacles out of view fade (ros-humble-spatio-temporal-voxel-layer)
            with_decaying_obstacles(
                params, decay, cfg['costmap'].get('obstacle_topic') or '/lidar/points', '/lidar/points',
                h_fov_deg=2 * max(abs(float(v)) for v in cfg['lidar']['horizontal_fov_deg']),
                v_fov_deg=2 * max(abs(float(v)) for v in cfg['lidar']['vertical_fov_deg']))
        return for_humble(params) if humble else params

    nav2 = real_yaml('nav2.yaml', value('nav2_params'), adapt_nav2)
    ekf = real_yaml('ekf.yaml', os.path.join(sim, 'config', 'ekf.yaml'),
                    ekf_for_humble if humble else (lambda d: d))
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
    camera = hw.get('camera') or {}
    yolo = hw.get('yolo') or {}
    reverse = value('reverse').lower() == 'true'

    sensors = [
        Node(package='truck_hw', executable='bno055_i2c', name='bno055', output='screen',
             condition=IfCondition(LaunchConfiguration('start_imu')),
             parameters=[{'frame_id': cfg['bno055']['frame_id'], 'topic': cfg['bno055']['imu_topic'],
                          'i2c_bus': int(imu['i2c_bus']), 'i2c_addr': int(imu['i2c_addr']),
                          'axis_map_config': int(imu.get('axis_map_config', 0x06)),
                          'axis_map_sign': int(imu.get('axis_map_sign', 0x04)),
                          'operation_mode': int(imu['operation_mode']),
                          'rate': float(imu['rate'])}]),
        # Humble: seyond_mapping's driver (source ~/lidar/inno-lidar-sdk/ros2_mapping_ws first).
        # It exits when the sensor is unplugged; lidar_respawn:=true retries every 3 s (sensors layer).
        Node(package='seyond_mapping', executable='seyond_pointcloud_node', output='screen',
             condition=IfCondition(LaunchConfiguration('start_lidar')),
             respawn=value('lidar_respawn').lower() == 'true', respawn_delay=3.0,
             parameters=[value('seyond_config')],
             remappings=[('points', lidar['input_topic'])]),
        Node(package='truck_hw', executable='lidar_adapter', output='screen',
             parameters=[{'input_topic': lidar['input_topic'], 'axes': lidar['axes'],
                          'restamp': bool(lidar['restamp'])}]),
        # Synthetic scene for the browser view until the real LiDAR publishes (sensors layer only)
        Node(package='truck_hw', executable='fake_lidar', output='screen',
             condition=IfCondition(LaunchConfiguration('fake_lidar')),
             parameters=[{**mount, 'box_min': box_min.tolist(), 'box_max': box_max.tolist(),
                          'real_topic': lidar['input_topic']}]),
        Node(package='truck_sim', executable='cloud_filter', output='screen',
             parameters=[{'enabled': bool(cfg['self_filter']['enabled']), **mount,
                          'box_min': box_min.tolist(), 'box_max': box_max.tolist()}]),
        # Per-scan floor fit -> /lidar/obstacles (real truck: the chassis pitches when driving).
        Node(package='truck_hw', executable='ground_filter', output='screen',
             condition=IfCondition(str(bool(cfg.get('costmap', {}).get('obstacle_topic'))).lower()),
             parameters=[{**mount, 'input_topic': '/lidar/points',
                          'output_topic': cfg.get('costmap', {}).get('obstacle_topic') or '/lidar/obstacles',
                          'min_height': float(cfg.get('costmap', {}).get('min_obstacle_height', 0.07)),
                          'max_height': 0.6}]),
        # Arducam UC-684 (USB): images on /camera/image_raw, live view on http://<pi>:8081.
        # Off by default until tested on the truck (start_camera:=true). The LiDAR path does not
        # depend on it: if the camera or this node fails, the truck drives exactly as before.
        Node(package='truck_hw', executable='camera_node', name='camera_node', output='screen',
             condition=IfCondition(LaunchConfiguration('start_camera')),
             # Ubuntu's OpenCV is built for NumPy 1.x; ~/.local has NumPy 2.2.6 (used by the rest of
             # the stack), which makes `import cv2` fail. This node alone uses the system NumPy.
             additional_env={'PYTHONNOUSERSITE': '1'},
             parameters=[{'device': str(camera.get('device', '/dev/mtr_camera')),
                          'width': int(camera.get('width', 1280)),
                          'height': int(camera.get('height', 720)),
                          'fps': float(camera.get('fps', 30.0)),
                          'frame_id': str(camera.get('frame_id', 'camera_optical_frame')),
                          'topic': str(camera.get('topic', '/camera/image_raw')),
                          'web_port': int(camera.get('web_port', 8081)),
                          'web_rotation_deg': int(camera.get('web_rotation_deg', 0))}]),
        # YOLO on the camera images -> /camera/detections (stamped with each image's time), and a
        # live view with the boxes on http://<pi>:8082. Needs start_camera:=true. Off by default;
        # like the camera, nothing in the LiDAR / Nav2 / gate path reads it.
        # No PYTHONNOUSERSITE here (unlike camera_node): rknn-toolkit-lite2 (NPU) or Ultralytics (CPU)
        # live in ~/.local with an OpenCV built for the NumPy 2.x there (docs/ORANGE_PI.md).
        # Subscribing also turns on camera_node's decode.
        Node(package='truck_hw', executable='yolo_node', name='yolo_node', output='screen',
             condition=IfCondition(LaunchConfiguration('start_yolo')),
             parameters=[{'model': str(yolo.get('model', 'yolo26n.pt')),
                          'image_topic': str(camera.get('topic', '/camera/image_raw')),
                          'detections_topic': str(yolo.get('detections_topic', '/camera/detections')),
                          'imgsz': int(yolo.get('imgsz', 640)),
                          'conf': float(yolo.get('conf', 0.25)),
                          'classes': [int(c) for c in yolo.get('classes', [0])] or [-1],
                          'max_rate': float(yolo.get('max_rate', 15.0)),
                          'npu_core': str(yolo.get('npu_core', '0')),
                          'web_port': int(yolo.get('web_port', 8082))}]),
        # Camera <-> LiDAR calibration as TF: lidar_link -> camera_link (camera.mount, fitted by
        # nav2_ws/camera_lidar_calib.py) -> camera_optical_frame (fixed: Z forward, X right, Y down).
        Node(package='tf2_ros', executable='static_transform_publisher', output='log',
             name='camera_mount_tf', condition=IfCondition(LaunchConfiguration('start_camera')),
             arguments=Mount.from_dict(camera.get('mount')).static_tf_args('lidar_link', 'camera_link')),
        Node(package='tf2_ros', executable='static_transform_publisher', output='log',
             name='camera_optical_tf', condition=IfCondition(LaunchConfiguration('start_camera')),
             arguments=Mount(roll_deg=-90, yaw_deg=-90).static_tf_args(
                 'camera_link', str(camera.get('frame_id', 'camera_optical_frame')))),
        # Browser view and mission control: http://<pi>:8090
        Node(package='truck_hw', executable='truck_viz', output='log',
             condition=IfCondition(LaunchConfiguration('viz')),
             parameters=[{**mount, 'outline': [float(v) for v in truck_outline(cfg)],
                          'obstacle_topic': cfg.get('costmap', {}).get('obstacle_topic') or '/lidar/points',
                          'box_min': box_min.tolist(), 'box_max': box_max.tolist(),
                          'imu_topic': cfg['bno055']['imu_topic'],
                          'reverse': reverse, 'max_speed': float(value('max_speed')),
                          # goals beyond the rolling global window cannot be planned: say so at once
                          'plan_range': (float(cfg['costmap']['global_rolling_size']) / 2 - 0.5
                                         if cfg.get('costmap', {}).get('global_rolling_size') else 0.0),
                          'turning_radius': turning_radius(cfg['wheels']['wheelbase'],
                                                           cfg['steering']['max_angle_deg'])}]),
    ]
    drive = [
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='log',
             parameters=[{'robot_description': urdf}]),
        Node(package='tf2_ros', executable='static_transform_publisher', output='log',
             arguments=['--frame-id', 'map', '--child-frame-id', 'odom']),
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
            suffix = '_humble' if humble else ''   # BehaviorTree.CPP v3 copies on Humble
            for key, file in (('default_nav_to_pose_bt_xml', f'to_pose{suffix}.xml'),
                              ('default_nav_through_poses_bt_xml', f'through_poses{suffix}.xml')):
                overrides[key] = os.path.join(sim, 'behavior_trees', file)
        drive.append(Node(package=package, executable=name, name=name, output='log',
                          parameters=[nav2, overrides], remappings=[('cmd_vel', '/nav/cmd_vel')]))
    drive += [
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
    part = value('part')
    if part not in ('all', 'sensors', 'drive'):
        raise ValueError(f'part must be all, sensors or drive, not {part!r}')
    return (sensors if part != 'drive' else []) + (drive if part != 'sensors' else [])


def generate_launch_description():
    sim = os.path.join(get_package_share_directory('truck_sim'), 'config')
    hw = os.path.join(get_package_share_directory('truck_hw'), 'config')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=os.path.join(hw, 'truck_real.yaml')),
        # The Orange Pi truck's own settings (truck_hw.yaml keeps the generic placeholders).
        DeclareLaunchArgument('hw_config', default_value=os.path.join(hw, 'truck_hw_pi.yaml')),
        DeclareLaunchArgument('nav2_params', default_value=os.path.join(sim, 'nav2.yaml')),
        DeclareLaunchArgument('planning_area', default_value=os.path.join(sim, 'planning_area.yaml')),
        DeclareLaunchArgument('backend', default_value='', description='Override dac.backend, e.g. mock'),
        DeclareLaunchArgument('start_imu', default_value='true'),
        DeclareLaunchArgument('start_lidar', default_value='true'),
        DeclareLaunchArgument('start_camera', default_value='false',
                              description='Arducam camera node: /camera/image_raw and live view on port 8081'),
        DeclareLaunchArgument('start_yolo', default_value='false',
                              description='YOLO on the camera: /camera/detections and boxes on port 8082'),
        DeclareLaunchArgument('viz', default_value='true', description='Browser view on port 8090'),
        DeclareLaunchArgument('seyond_config', default_value=os.path.join(hw, 'seyond.yaml')),
        DeclareLaunchArgument('max_speed', default_value='0.4', description='Gate speed cap, m/s'),
        # Reversing is blind (no LiDAR behind) and the remote's reverse behaviour is unmeasured.
        DeclareLaunchArgument('reverse', default_value='false'),
        DeclareLaunchArgument('part', default_value='all', description='all, sensors or drive'),
        DeclareLaunchArgument('fake_lidar', default_value='false',
                              description='Synthetic LiDAR scene until the real one publishes (view only)'),
        DeclareLaunchArgument('lidar_respawn', default_value='false',
                              description='Restart the LiDAR driver every 3 s while the sensor is missing'),
        OpaqueFunction(function=launch_setup),
    ])
