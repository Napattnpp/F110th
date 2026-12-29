import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'autodrive_f110th_adapter'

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
    maintainer='Napat',
    maintainer_email='napat@f110th.local',
    description='Adapter bridging AutoDRIVE RoboRacer topics to the F110th ROS 2 stack.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'adapter_node = autodrive_f110th_adapter.adapter_node:main',
        ],
    },
)
