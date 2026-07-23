import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'aarukal_odometry'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ktamilmani',
    maintainer_email='kavikabilan37@gmail.com',
    description='Leg-kinematic odometry, visual odometry and EKF fusion for aarukal_bot.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'leg_odometry_node = aarukal_odometry.leg_odometry_node:main',
            'lite_ekf_node = aarukal_odometry.lite_ekf_node:main',
        ],
    },
)
