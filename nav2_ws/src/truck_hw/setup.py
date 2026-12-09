from glob import glob

from setuptools import setup

NAME = 'truck_hw'
setup(
    name=NAME,
    version='0.1.0',
    packages=[NAME],
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{NAME}']),
        (f'share/{NAME}', ['package.xml']),
        (f'share/{NAME}/config', glob('config/*')),
        (f'share/{NAME}/launch', glob('launch/*.launch.py')),
        (f'share/{NAME}/web', glob('web/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='MTR team',
    maintainer_email='developer@example.com',
    description='Real WPL D12 truck hardware layer',
    license='MIT',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'pot_driver = truck_hw.pot_driver:main',
        'dac_tool = truck_hw.dac_tool:main',
        'lidar_adapter = truck_hw.lidar_adapter:main',
        'remote_sim = truck_hw.remote_sim:main',
        'bno055_i2c = truck_hw.bno055_i2c:main',
        'ground_filter = truck_hw.ground_filter:main',
        'truck_viz = truck_hw.truck_viz:main',
        'fake_lidar = truck_hw.fake_lidar:main',
        'camera_node = truck_hw.camera_node:main',
        'people_tracker = truck_hw.people_tracker:main',
    ]},
)
