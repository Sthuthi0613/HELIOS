import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'helios_mission_manager'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='maiya',
    maintainer_email='maiya@todo.todo',
    description='HELIOS underground tunnel mission and obstacle avoidance',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'obstacle_avoidance = helios_mission_manager.obstacle_avoidance:main',
            'fleet_coordinator = helios_mission_manager.fleet_coordinator:main',
            'swarm_node = helios_mission_manager.swarm_node:main',
        ],
    },
)
