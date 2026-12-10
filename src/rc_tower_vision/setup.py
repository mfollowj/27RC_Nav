from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'rc_tower_vision'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='SCU27RC',
    maintainer_email='rc@scu.edu.cn',
    description='TowerPose V6.0 ROS 2 4D Pose perception node',
    license='MIT',
    entry_points={
        'console_scripts': [
            'tower_vision_node = rc_tower_vision.tower_vision_node:main',
        ],
    },
)
