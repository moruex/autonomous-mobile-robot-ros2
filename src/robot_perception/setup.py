from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'robot_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='moruex',
    maintainer_email='183862915+moruex@users.noreply.github.com',
    description='Real-time YOLO11n and ByteTrack object detection and tracking package for ROS 2 Jazzy.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'detector_node = robot_perception.detector_node:main',
        ],
    },
)
