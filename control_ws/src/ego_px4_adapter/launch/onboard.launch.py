from launch import LaunchDescription
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():

    package_share = get_package_share_directory(
        'ego_px4_adapter'
    )

    config_file = os.path.join(
        package_share,
        'config',
        'onboard.yaml',
    )

    follower = Node(
        package='ego_px4_adapter',
        executable='ego_px4_follower',
        name='ego_px4_follower',
        output='screen',
        parameters=[config_file],
    )

    return LaunchDescription([
        follower,
    ])
