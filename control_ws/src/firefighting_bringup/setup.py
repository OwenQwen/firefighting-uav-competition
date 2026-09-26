from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'firefighting_bringup'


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
    ],

    install_requires=['setuptools'],
    zip_safe=True,

    maintainer='owen',
    maintainer_email='owen@todo.todo',

    description=(
        'Bringup package for the firefighting UAV '
        'simulation and onboard autonomy stack.'
    ),

    license='TODO',

    entry_points={
        'console_scripts': [],
    },
)
