from glob import glob

from setuptools import setup

NAME = 'truck_sim'
setup(
    name=NAME,
    version='0.1.0',
    packages=[NAME],
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{NAME}']),
        (f'share/{NAME}', ['package.xml']),
        (f'share/{NAME}/config', glob('config/*')),
        (f'share/{NAME}/launch', glob('launch/*.launch.py')),
        (f'share/{NAME}/rviz', glob('rviz/*.rviz')),
        (f'share/{NAME}/urdf', glob('urdf/*.xacro')),
        (f'share/{NAME}/worlds', glob('worlds/*')),
        (f'share/{NAME}/behavior_trees', glob('behavior_trees/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='MTR team',
    maintainer_email='developer@example.com',
    description='Gazebo simulation of the WPL D12 RC truck with a Seyond D1R LiDAR',
    license='MIT',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'cloud_filter = truck_sim.cloud_filter:main',
        'cmd_gate = truck_sim.cmd_gate:main',
        'ground_truth_localization = truck_sim.ground_truth_localization:main',
        'waypoints = truck_sim.waypoints:main',
        'mission = truck_sim.mission:main',
        'bno055_conditioner = truck_sim.bno055_conditioner:main',
        'lidar_odometry = truck_sim.lidar_odometry:main',
        'pose_error = truck_sim.pose_error:main',
        'click_goal = truck_sim.click_goal:main',
        'check_no_cheat = truck_sim.check_no_cheat:main',
    ]},
)
