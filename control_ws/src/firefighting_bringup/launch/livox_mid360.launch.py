import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    bringup_share = get_package_share_directory(
        'firefighting_bringup'
    )

    config_file = os.path.join(
        bringup_share,
        'config',
        'MID360_config.json'
    )

    livox_driver = Node(
        package='livox_ros_driver2',
        executable='livox_ros_driver2_node',
        name='livox_lidar_publisher',
        output='screen',

        parameters=[
            {
                # 1 = Livox CustomMsg
                # Required by current FAST-LIO configuration
                'xfer_format': 1,

                'multi_topic': 0,
                'data_src': 0,

                'publish_freq': 10.0,

                'output_data_type': 0,

                'frame_id': 'livox_frame',

                'lvx_file_path': '',

                'user_config_path': config_file,

                'cmdline_input_bd_code': '',
            }
        ],
    )

    return LaunchDescription([
        livox_driver,
    ])
