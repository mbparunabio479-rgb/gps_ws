from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'irc_gps_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools', 'utm', 'pyserial'],
    zip_safe=True,
    maintainer='aruna',
    maintainer_email='aruna@qbotix.local',
    description='QBotix Ares Stage 1 GPS + Pixhawk autonomous point-to-point navigation',
    license='Apache-2.0',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'navigation_controller = irc_gps_navigation.navigation_controller:main',
            'goal_manager = irc_gps_navigation.goal_manager:main',
            'serial_bridge = irc_gps_navigation.serial_bridge:main',
            'heading_calibrator = irc_gps_navigation.heading_calibrator:main',
        ],
    },
)
