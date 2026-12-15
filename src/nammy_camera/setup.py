# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)

import os
from glob import glob
from setuptools import setup, find_packages

package_name = 'nammy_camera'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Naman Harshwal',
    maintainer_email='namanharshwal@gmail.com',
    description='Gazebo Simulation Vision Segmentation and Obstacle Summary Node',
    license='Proprietary - All Rights Reserved',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'sim_hotel_vision_node = nammy_camera.sim_hotel_vision_node:main',
        ],
    },
)
