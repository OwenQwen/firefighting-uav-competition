import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)

from launch.launch_description_sources import (
    PythonLaunchDescriptionSource,
)

from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():

    # ============================================================
    # Launch arguments
    # ============================================================

    drone_id = LaunchConfiguration('drone_id')

    max_vel = LaunchConfiguration('max_vel')
    max_acc = LaunchConfiguration('max_acc')
    planning_horizon = LaunchConfiguration('planning_horizon')

    map_size_x = LaunchConfiguration('map_size_x')
    map_size_y = LaunchConfiguration('map_size_y')
    map_size_z = LaunchConfiguration('map_size_z')

    # ============================================================
    # Package paths
    # ============================================================

    ego_share = get_package_share_directory(
        'ego_planner'
    )

    adapter_share = get_package_share_directory(
        'ego_px4_adapter'
    )

    ego_launch = os.path.join(
        ego_share,
        'launch',
        'advanced_param.launch.py',
    )

    follower_launch = os.path.join(
        adapter_share,
        'launch',
        'sim.launch.py',
    )

    # ============================================================
    # Gazebo -> EGO bridge
    # ============================================================

    sim_bridge = Node(
        package='fire_sim_bridge',
        executable='fire_sim_bridge',
        name='fire_sim_bridge',
        output='screen',
    )

    # ============================================================
    # EGO planner
    # ============================================================

    ego_planner = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            ego_launch
        ),
        launch_arguments={
            'drone_id': drone_id,

            'map_size_x_': map_size_x,
            'map_size_y_': map_size_y,
            'map_size_z_': map_size_z,

            'odometry_topic': 'visual_slam/odom',
            'cloud_topic': 'pcl_render_node/cloud',

            'flight_type': '1',
            'obj_num_set': '0',

            'max_vel': max_vel,
            'max_acc': max_acc,
            'planning_horizon': planning_horizon,
        }.items(),
    )

    # ============================================================
    # EGO B-spline -> PositionCommand
    # ============================================================

    traj_server = Node(
        package='ego_planner',
        executable='traj_server',
        name='traj_server',
        output='screen',
    )

    # ============================================================
    # PositionCommand -> PX4 Offboard follower
    #
    # sim.launch.py inside ego_px4_adapter supplies:
    #
    # world_odom_topic = /sim/odom
    # ego_cmd_topic    = /drone_0_planning/pos_cmd
    #
    # ============================================================

    ego_px4_follower = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            follower_launch
        ),
    )

    # ============================================================
    # Complete bringup
    # ============================================================

    return LaunchDescription([

        DeclareLaunchArgument(
            'drone_id',
            default_value='0',
        ),

        DeclareLaunchArgument(
            'map_size_x',
            default_value='6.0',
        ),

        DeclareLaunchArgument(
            'map_size_y',
            default_value='6.0',
        ),

        DeclareLaunchArgument(
            'map_size_z',
            default_value='3.0',
        ),

        DeclareLaunchArgument(
            'max_vel',
            default_value='0.6',
        ),

        DeclareLaunchArgument(
            'max_acc',
            default_value='0.8',
        ),

        DeclareLaunchArgument(
            'planning_horizon',
            default_value='3.0',
        ),

        sim_bridge,
        ego_planner,
        traj_server,
        ego_px4_follower,
    ])
