import os
from glob import glob
from setuptools import find_packages, setup


package_name = 'ur_demo'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # 新增两行：安装 launch 和 config
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.launch.py'))),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wenze',
    maintainer_email='hulihutu77@gmail.com',
    description='Simulated UR5e moving through target poses with obstacle avoidance using MoveIt 2 (moveit_py), plus a small motion planner comparison.',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'patrol = ur_demo.patrol:main',
            'benchmark = ur_demo.benchmark:main',
            'show_states = ur_demo.show_states:main',
        ],
    },
)
