from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'obstacle_avoidance'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='abhiram',
    maintainer_email='abhiramponnada67@gmail.com',
    description='Autonomous obstacle avoidance node for a ROS 2 mobile robot.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'obstacle_avoidance = obstacle_avoidance.obstacle_avoidance:main',
        ],
    },
)
