import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():

    # ------------------------------------------------------------
    # FAST-LIO
    # ------------------------------------------------------------
    fast_lio_share = get_package_share_directory('fast_lio')

    fast_lio = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                fast_lio_share,
                'launch',
                'mapping.launch.py',
            )
        )
    )

    # ------------------------------------------------------------
    # FAST-LIO -> PX4 EKF2
    # ------------------------------------------------------------
    lio_px4_bridge = Node(
        package='lio_px4_bridge',
        executable='lio_px4_bridge',
        name='lio_px4_bridge',
        output='screen',
    )

    # ------------------------------------------------------------
    # FAST-LIO -> EGO unified odometry
    # ------------------------------------------------------------
    ego_odom_relay = Node(
        package='ego_odom_relay',
        executable='ego_odom_relay',
        name='ego_odom_relay',
        output='screen',
    )

    # ------------------------------------------------------------
    # FAST-LIO point cloud -> EGO unified cloud
    # ------------------------------------------------------------
    ego_cloud_relay = Node(
        package='ego_cloud_relay',
        executable='ego_cloud_relay',
        name='ego_cloud_relay',
        output='screen',
    )

    # ------------------------------------------------------------
    # EGO planner
    # ------------------------------------------------------------
    ego_share = get_package_share_directory('ego_planner')

    ego_planner = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                ego_share,
                'launch',
                'advanced_param.launch.py',
            )
        ),
        launch_arguments={
            'drone_id': '0',

            'map_size_x_': '6.0',
            'map_size_y_': '6.0',
            'map_size_z_': '3.0',

            'odometry_topic': 'visual_slam/odom',
            'cloud_topic': 'pcl_render_node/cloud',

            'flight_type': '1',
            'obj_num_set': '0',

            'max_vel': '0.6',
            'max_acc': '0.8',
            'planning_horizon': '3.0',
        }.items(),
    )

    # ------------------------------------------------------------
    # EGO B-spline -> PositionCommand
    # ------------------------------------------------------------
    traj_server = Node(
        package='ego_planner',
        executable='traj_server',
        name='traj_server',
        output='screen',
    )

    # ------------------------------------------------------------
    # EGO PositionCommand -> PX4 Offboard
    # Loads onboard.yaml:
    #
    # world_odom_topic:
    #   /drone_0_visual_slam/odom
    # ------------------------------------------------------------
    adapter_share = get_package_share_directory(
        'ego_px4_adapter'
    )

    ego_px4_follower = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                adapter_share,
                'launch',
                'onboard.launch.py',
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
