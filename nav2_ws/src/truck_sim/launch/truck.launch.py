"""Truck simulation, step 1: Gazebo world + truck, ROS bridges, robot model, LiDAR self-filter.

No autonomy. Normally started headless through nav2_ws/truck_run.sh; open the Gazebo window
separately with nav2_ws/truck_gui.sh.
"""
import math
import os
import subprocess
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro
import yaml

from truck_sim.config_tools import (BNO055_SIM_IMU, BNO055_SIM_MAG, LOCALIZATION_MODES,
                                    bridge_entries, load_config, scaled_min_points, self_filter_box,
                                    world_sdf)

BNO055_PARAMS = ('gyro_bias_initial_stddev', 'gyro_bias_drift_stddev', 'gyro_bias_correlation_time',
                 'heading_offset_deg', 'heading_drift_stddev_deg', 'heading_correlation_time',
                 'orientation_noise_deg', 'gyro_noise_stddev', 'accel_noise_stddev', 'mag_noise_stddev')


def truthy(context, name):
    return LaunchConfiguration(name).perform(context).strip().lower() in ('1', 'true', 'yes')


def optional_float(context, name):
    value = LaunchConfiguration(name).perform(context).strip()
    return float(value) if value else None


def optional_bool(context, name):
    value = LaunchConfiguration(name).perform(context).strip()
    return truthy(context, name) if value else None


def launch_setup(context):
    share = get_package_share_directory('truck_sim')
    out_dir = tempfile.mkdtemp(prefix='truck_sim_')
    localization = LaunchConfiguration('localization').perform(context)
    if localization not in LOCALIZATION_MODES:
        raise RuntimeError(f'localization must be one of {LOCALIZATION_MODES}, not {localization!r}')

    cfg = load_config(LaunchConfiguration('config').perform(context),
                      full_res=truthy(context, 'lidar_full_res'),
                      payload_mass=optional_float(context, 'payload_mass'),
                      lidar_pitch_deg=optional_float(context, 'lidar_pitch_deg'),
                      lidar_imu=optional_bool(context, 'lidar_imu'))
    merged = os.path.join(out_dir, 'truck.yaml')
    with open(merged, 'w') as stream:
        yaml.safe_dump(cfg, stream)

    with open(os.path.join(share, 'config', 'bridge.yaml')) as stream:
        static_bridge = yaml.safe_load(stream)
    bridge = os.path.join(out_dir, 'bridge.yaml')
    with open(bridge, 'w') as stream:
        yaml.safe_dump(bridge_entries(cfg, static_bridge), stream, sort_keys=False)

    with open(os.path.join(share, 'worlds', 'truck_world.sdf.in')) as stream:
        template = stream.read()
    with open(LaunchConfiguration('world_config').perform(context)) as stream:
        world_cfg = yaml.safe_load(stream)
    world = os.path.join(out_dir, 'truck_world.sdf')
    with open(world, 'w') as stream:
        stream.write(world_sdf(template, world_cfg, truthy(context, 'obstacles')))

    urdf = xacro.process_file(os.path.join(share, 'urdf', 'truck.urdf.xacro'),
                              mappings={'config': merged}).toxml()
    urdf_path = os.path.join(out_dir, 'truck.urdf')
    with open(urdf_path, 'w') as stream:
        stream.write(urdf)
    sdf = subprocess.run(['gz', 'sdf', '-p', urdf_path], check=True, capture_output=True,
                         text=True).stdout

    spawn = cfg['spawn']
    mount = cfg['lidar']['mount']
    box_min, box_max = self_filter_box(cfg)
    samples = cfg['lidar']['samples']
    payload = cfg['payload']['total_mass']
    print(f'[truck_sim] LiDAR {samples[0]}x{samples[1]} @ {cfg["lidar"]["update_rate"]} Hz, '
          f'pitch {mount["pitch_deg"]} deg; payload {payload} kg; BNO055 on '
          f'{cfg["bno055"]["imu_topic"]} ({cfg["bno055"]["frame_id"]}); LiDAR IMU '
          f'{cfg["lidar_imu"]["topic"] if cfg["lidar_imu"]["enabled"] else "disabled"}; '
          f'generated files in {out_dir}')

    gui = truthy(context, 'gui')
    gz = ExecuteProcess(cmd=['gz', 'sim', '-r', *([] if gui else ['-s']), world], output='screen')
    actions = [
        gz,
        RegisterEventHandler(OnProcessExit(target_action=gz, on_exit=[
            EmitEvent(event=Shutdown(reason='Gazebo exited'))])),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-string', sdf, '-name', 'truck', '-allow_renaming', 'false',
                        '-x', str(spawn['x']), '-y', str(spawn['y']), '-z', '0.002',
                        '-Y', str(math.radians(spawn['yaw_deg']))]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='truck_bridge',
             output='log',
             parameters=[{'config_file': bridge, 'use_sim_time': True}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='log',
             parameters=[{'robot_description': urdf, 'use_sim_time': True}]),
        Node(package='truck_sim', executable='cloud_filter', output='screen',
             parameters=[{'use_sim_time': True,
                          'enabled': bool(cfg['self_filter']['enabled']),
                          'mount_xyz': [float(mount['x']), float(mount['y']), float(mount['z'])],
                          'mount_rpy': [math.radians(mount[k]) for k in
                                        ('roll_deg', 'pitch_deg', 'yaw_deg')],
                          'box_min': box_min.tolist(), 'box_max': box_max.tolist()}]),
    ]
    bno = cfg['bno055']
    actions.append(Node(
        package='truck_sim', executable='bno055_conditioner', output='screen',
        parameters=[{'use_sim_time': True, 'imu_in': BNO055_SIM_IMU, 'mag_in': BNO055_SIM_MAG,
                     'imu_out': bno['imu_topic'], 'mag_out': bno['mag_topic'],
                     'mag_hard_iron_offset': [float(v) for v in bno['mag_hard_iron_offset']],
                     'seed': int(bno['seed'])}
                    | {k: float(bno[k]) for k in BNO055_PARAMS}]))
    mount_rpy = [math.radians(mount[k]) for k in ('roll_deg', 'pitch_deg', 'yaw_deg')]
    if localization == 'ground_truth':
        actions.append(Node(package='truck_sim', executable='ground_truth_localization',
                            output='screen', parameters=[{'use_sim_time': True}]))
    else:
        odom_yaml = os.path.join(share, 'config', 'lidar_odometry.yaml')
        with open(odom_yaml) as stream:
            full_res_min = yaml.safe_load(stream)['lidar_odometry']['ros__parameters']['min_points']
        min_points = scaled_min_points(full_res_min, cfg)
        actions += [
            Node(package='tf2_ros', executable='static_transform_publisher', output='log',
                 arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
                 parameters=[{'use_sim_time': True}]),
            Node(package='truck_sim', executable='lidar_odometry', output='screen',
                 parameters=[odom_yaml, {
                     'use_sim_time': True,
                     'min_points': min_points,
                     'mount_xyz': [float(mount['x']), float(mount['y']), float(mount['z'])],
                     'mount_rpy': mount_rpy}]),
            Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
                 output='log', parameters=[os.path.join(share, 'config', 'ekf.yaml'),
                                           {'use_sim_time': True, 'imu0': bno['imu_topic']}]),
        ]
    if truthy(context, 'rviz'):
        actions.append(Node(package='rviz2', executable='rviz2', output='log',
                            arguments=['-d', os.path.join(share, 'rviz', 'truck.rviz')],
                            parameters=[{'use_sim_time': True}]))
    return actions


def generate_launch_description():
    share = get_package_share_directory('truck_sim')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=os.path.join(share, 'config', 'truck.yaml'),
                              description='Truck dimensions, masses, mounts, limits'),
        DeclareLaunchArgument('world_config', default_value=os.path.join(share, 'config', 'world.yaml'),
                              description='Obstacle list'),
        DeclareLaunchArgument('obstacles', default_value='true', description='Add the obstacles'),
        DeclareLaunchArgument('gui', default_value='false',
                              description='Start Gazebo with its window in this process (normally use truck_gui.sh instead)'),
        DeclareLaunchArgument('rviz', default_value='false', description='Open RViz'),
        DeclareLaunchArgument('lidar_full_res', default_value='true',
                              description='Real D1R resolution, lidar.samples_full_res (256x192); '
                                          'false = the lighter lidar.samples'),
        DeclareLaunchArgument('payload_mass', default_value='',
                              description='Override payload.total_mass in kg (includes the LiDAR)'),
        DeclareLaunchArgument('lidar_pitch_deg', default_value='',
                              description='Override lidar.mount.pitch_deg (positive = down)'),
        DeclareLaunchArgument('lidar_imu', default_value='',
                              description='Override lidar_imu.enabled (true/false)'),
        DeclareLaunchArgument('localization', default_value='sensors',
                              description='sensors (LiDAR + BNO055) or ground_truth (simulator pose: CHEAT baseline)'),
        OpaqueFunction(function=launch_setup),
    ])
