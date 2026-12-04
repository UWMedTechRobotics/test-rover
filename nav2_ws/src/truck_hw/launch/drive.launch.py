"""Drive layer on top of sensors.launch.py: localization, Nav2, the arming gate and the pot driver.
Comes up DISARMED. Started and stopped by the browser page (rover-drive.service, or as a child of
truck_viz where the service is not installed).

    ros2 launch truck_hw drive.launch.py                 # backend from truck_hw_pi.yaml
    ros2 launch truck_hw drive.launch.py backend:=mock   # dry run: the DAC is never written
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    real = os.path.join(get_package_share_directory('truck_hw'), 'launch', 'real.launch.py')
    return LaunchDescription([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(real), launch_arguments={'part': 'drive'}.items())])
