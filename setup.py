"""Installation script for AeroHalo360."""

from setuptools import setup
import os
from glob import glob

package_name = 'aerohalo360'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        # ROS2 expects these in share/
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'),
         glob('config/*.yaml')),
        # ament index marker
        (os.path.join('share', 'ament_index', 'resource_index', 'packages'),
         [os.path.join('resource', package_name)]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AeroHalo360 Team',
    maintainer_email='user@example.com',
    description='ROS2-based 360° LiDAR obstacle avoidance bridge for ArduPilot',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'processor_node = aerohalo360.processor_node:main',
            'mavlink_node = aerohalo360.mavlink_node:main',
            'planner_node = aerohalo360.planner_node:main',
            'watchdog_node = aerohalo360.watchdog_node:main',
        ],
    },
)
