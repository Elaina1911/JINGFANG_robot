from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'imu_usb'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hiwonder',
    maintainer_email='hiwonder@todo.todo',
    description='USB serial IMU ROS2 driver and RViz2 visualization.',
    license='TODO',
    entry_points={
        'console_scripts': [
            'imu_usb_node = imu_usb.imu_usb_node:main',
        ],
    },
)
