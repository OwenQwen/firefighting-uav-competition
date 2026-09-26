from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'ego_px4_adapter'


setup(
    name=package_name,
    version='1.0.0',

    packages=find_packages(exclude=['test']),

    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        (
            'share/' + package_name,
            ['package.xml'],
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py'),
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml'),
        ),
    ],

    install_requires=['setuptools'],
    zip_safe=True,

    maintainer='owen',
    maintainer_email='owen@todo.todo',

    description=(
        'PX4 adapter and safe EGO trajectory follower for the '
        'firefighting UAV.'
    ),

    license='TODO',

    extras_require={
        'test': [
            'pytest',
        ],
    },

    entry_points={
        'console_scripts': [
            'ego_px4_adapter = ego_px4_adapter.adapter:main',
            'px4_hover_test = ego_px4_adapter.hover_test:main',
            'preset_mission = ego_px4_adapter.preset_mission:main',
            'local_mission = ego_px4_adapter.local_mission:main',
            'ego_px4_follower = ego_px4_adapter.ego_px4_follower:main',
        ],
    },
)
