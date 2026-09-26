import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import (
    PythonLaunchDescriptionSource,
)
from launch_ros.actions import Node


def generate_launch_description():

    bringup_share = get_package_share_directory(
        'firefighting_bringup'
    )

    fast_lio_share = get_package_share_directory(
        'fast_lio'
    )

    ego_share = get_package_share_directory(
        'ego_planner'
    )

    adapter_share = get_package_share_directory(
        'ego_px4_adapter'
    )

    # ========================================================
    # FAST-LIO
    # ========================================================

    fast_lio = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                fast_lio_share,
                'launch',
                'mapping.launch.py'
            )
        ),

        launch_arguments={
            'use_sim_time': 'false',

            'config_path': os.path.join(
                bringup_share,
                'config'
            ),

            'config_file': 'fast_lio_mid360.yaml',

            # Jetson is headless in normal flight operation.
            'rviz': 'false',
        }.items(),
    )

    # ========================================================
    # FAST-LIO -> PX4 EKF2
    # ========================================================

    lio_px4_bridge = Node(
        package='lio_px4_bridge',
        executable='lio_px4_bridge',
        name='lio_px4_bridge',
        output='screen',
    )

    # ========================================================
    # FAST-LIO -> EGO standardized interfaces
    # ========================================================

    ego_odom_relay = Node(
        package='ego_odom_relay',
        executable='ego_odom_relay',
        name='ego_odom_relay',
        output='screen',
    )

    ego_cloud_relay = Node(
        package='ego_cloud_relay',
        executable='ego_cloud_relay',
        name='ego_cloud_relay',
        output='screen',
    )

    # ========================================================
    # EGO Planner
    # ========================================================

    ego_planner = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                ego_share,
                'launch',
                'advanced_param.launch.py'
            )
        ),

        launch_arguments={
            'drone_id': '0',

            'map_size_x_': '6.0',
            'map_size_y_': '6.0',
            'map_size_z_': '3.0',

            'odometry_topic':
                'visual_slam/odom',

            'cloud_topic':
                'pcl_render_node/cloud',

            'flight_type': '1',
            'obj_num_set': '0',

            'max_vel': '0.6',
            'max_acc': '0.8',

            'planning_horizon': '3.0',
        }.items(),
    )

    # ========================================================
    # EGO trajectory server
    # ========================================================

    traj_server = Node(
        package='ego_planner',
        executable='traj_server',
        name='traj_server',
        output='screen',
    )

    # ========================================================
    # EGO -> PX4 follower
    #
    # Starts in IDLE.
    # Never automatically arms the aircraft.
    # ========================================================

    ego_px4_follower = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                adapter_share,
                'launch',
                'onboard.launch.py'
            )
        )
    )

    return LaunchDescription([
        fast_lio,

        lio_px4_bridge,

        ego_odom_relay,
        ego_cloud_relay,

        ego_planner,
        traj_server,

        ego_px4_follower,
    ])
