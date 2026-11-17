from glob import glob

from setuptools import find_packages, setup

package_name = 'aarukal_fault_tolerance'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/policies', glob('policies/*.npz')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ktamilmani',
    maintainer_email='kavikabilan37@gmail.com',
    description='Keeps aarukal_bot walking on five legs after one joint breaks.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'break_joint = aarukal_fault_tolerance.break_joint:main',
            'joint_status = aarukal_fault_tolerance.joint_status:main',
            'safe_leg_pose = aarukal_fault_tolerance.safe_leg_pose:main',
            'five_leg_walk = aarukal_fault_tolerance.five_leg_walk:main',
            'fault_walk = aarukal_fault_tolerance.fault_walk:main',
            'measure_walk = aarukal_fault_tolerance.measure_walk:main',
        ],
    },
)
