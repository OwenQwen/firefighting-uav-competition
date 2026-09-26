from setuptools import find_packages, setup

package_name = 'lio_px4_bridge'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Owen',
    maintainer_email='owen@localhost',
    description='FAST-LIO odometry to PX4 VehicleOdometry bridge',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'lio_px4_bridge = lio_px4_bridge.lio_px4_bridge:main',
        ],
    },
)
