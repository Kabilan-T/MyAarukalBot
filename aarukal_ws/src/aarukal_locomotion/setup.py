import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'aarukal_locomotion'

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
    description='Tripod gait engine and joystick control panel for aarukal_bot.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'gait_engine = aarukal_locomotion.gait_engine:main',
            'locomotion_panel = aarukal_locomotion.locomotion_panel:main',
        ],
    },
)
