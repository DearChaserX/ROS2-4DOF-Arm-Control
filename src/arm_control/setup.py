import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'arm_control'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yassin Kareem',
    maintainer_email='yassin@example.com',
    description='Trajectory control, GUI, serial bridge, and autonomous PickAndPlace action server',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'trajectory_publisher = arm_control.trajectory_publisher:main',
            'slider_gui = arm_control.slider_gui:main',
            'serial_bridge = arm_control.serial_bridge:main',
            'pick_and_place_server = arm_control.pick_and_place_server:main',
        ],
    },
)
