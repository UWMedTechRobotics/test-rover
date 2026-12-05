"""Sensors layer, started at boot by rover-sensors.service: IMU, LiDAR (retried until plugged in),
filters and the browser view on :8090. No Nav2, no gate, no pot driver: the truck cannot move.

    ros2 launch truck_hw sensors.launch.py
    ros2 launch truck_hw sensors.launch.py fake_lidar:=false

Until the real LiDAR publishes, fake_lidar shows a synthetic scene (SIMULATED LIDAR banner).
The page's Start button adds drive.launch.py on top.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    real = os.path.join(get_package_share_directory('truck_hw'), 'launch', 'real.launch.py')
    return LaunchDescription([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(real),
        launch_arguments={'part': 'sensors', 'lidar_respawn': 'true', 'fake_lidar': 'true',
                          # camera: tested on the truck 2026-12-04 (1280x720 at ~30 fps); the page's Camera tab
                          'start_camera': 'true'}.items())])
