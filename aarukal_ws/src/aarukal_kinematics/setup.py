import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'aarukal_kinematics'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ktamilmani',
    maintainer_email='kavikabilan37@gmail.com',
    description='Closed-form leg kinematics: coxa/femur/tibia forward and inverse solve.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'leg_movement_check = aarukal_kinematics.leg_movement_check:main',
        ],
    },
)
