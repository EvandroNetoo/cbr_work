import os
from glob import glob

from setuptools import setup


package_name = 'bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md', 'NETWORK_VALIDATION.md']),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'),
         glob('config/*.env') + glob('config/*.yaml') + glob('config/*.rviz') + glob('config/*.xml')),
        (os.path.join('share', package_name, 'scripts'),
         glob('scripts/*.bash') + glob('scripts/*.py')),
        (os.path.join('share', package_name, 'config', 'zenoh'), glob('config/zenoh/*.json5')),
        (os.path.join('share', package_name, 'systemd'), glob('systemd/*')),
        (os.path.join('share', package_name, 'maps'),
         glob('maps/*.yaml') + glob('maps/*.pgm')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='author',
    maintainer_email='todo@todo.com',
    description='Embedded CBR robot bringup',
    license='GPL-3.0-only',
    entry_points={'console_scripts': [
        'base_network_guard = bringup.base_network_guard:main',
        'follow_logs = bringup.follow_logs:main',
        'publish_robot_description = bringup.robot_description_publisher:main',
        'wait_for_hardware_states = bringup.wait_for_hardware_states:main',
        'xbox_base_teleop = bringup.xbox_base_teleop:main',
    ]},
)
