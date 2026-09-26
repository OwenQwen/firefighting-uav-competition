import os

from glob import glob
from setuptools import find_packages, setup


package_name = 'firefighting_bringup'


setup(
    name=package_name,
    version='1.0.0',

    packages=find_packages(),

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
            os.path.join(
                'share',
                package_name,
                'launch'
            ),
            glob('launch/*.launch.py'),
        ),

        (
            os.path.join(
                'share',
                package_name,
                'config'
            ),
            glob('config/*'),
        ),
    ],

    install_requires=['setuptools'],

    zip_safe=True,

    maintainer='Owen',
    maintainer_email='owen@localhost',

    description=(
        'Unified bringup for firefighting UAV autonomy stack'
    ),

    license='Apache-2.0',
)
