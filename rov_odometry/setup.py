from setuptools import setup
import os
from glob import glob

package_name = 'rov_odometry'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'models'),
            glob('models/*.pt')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'yolo_node         = rov_odometry.yolo_node:main',
            'gate_mission_node = rov_odometry.gate_mission_node:main',
            'visual_odometry_node = rov_odometry.visual_odometry_node:main',
        ],
    },
)
