from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'bungy_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Install launch files
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        # Install config files
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml') + glob('config/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='David Ney',
    maintainer_email='david.ney@live.com',
    description='Bringup for the Bungy robot (ros2_control, sensors, EKF, teleop)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'twist_to_stamped_relay = bungy_bringup.twist_to_stamped_relay:main',
            'drive_straight_test = bungy_bringup.drive_straight_test:main',
            'pause_node = bungy_bringup.pause_node:main',
            'joystick_gate = bungy_bringup.joystick_gate:main',
            'nav2_startup = bungy_bringup.nav2_startup:main',
            'battery_node = bungy_bringup.battery_node:main',
            'tof_node = bungy_bringup.tof_node:main',
            'bumper_node = bungy_bringup.bumper_node:main',
            'safety_filter = bungy_bringup.safety_filter:main',
            'explorer = bungy_bringup.explorer:main',
            'camera_node = bungy_bringup.camera_node:main',
        ],
    },
)