import os
import shutil
from shlex import quote

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node, SetParameter
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    project_dir = os.environ.get('FIRE_UAV_ROOT', os.path.expanduser('~/firefighting_uav'))

    px4_dir = os.path.join(
        project_dir,
        'px4',
        'PX4-Autopilot'
    )

    gazebo_models = os.path.join(
        project_dir,
        'gazebo_models'
    )

    world_file = os.path.join(
        gazebo_models,
        'fire_rescue_arena_demo.sdf'
    )

    bridge_yaml = os.path.join(
        project_dir,
        'config',
        'gz_bridge.yaml'
    )

    gz_env = os.path.join(
        px4_dir,
        'build',
        'px4_sitl_default',
        'rootfs',
        'gz_env.sh'
    )

    ego_share = get_package_share_directory('ego_planner')

    ego_launch = os.path.join(
        ego_share,
        'launch',
        'advanced_param.launch.py'
    )

    rviz_launch = os.path.join(
        ego_share,
        'launch',
        'rviz.launch.py'
    )

    # ---------------------------------------------------------
    # Launch arguments
    # ---------------------------------------------------------

    use_rviz = LaunchConfiguration('rviz')
    use_adapter = LaunchConfiguration('adapter')

    declare_rviz = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Launch RViz'
    )

    declare_adapter = DeclareLaunchArgument(
        'adapter',
        default_value='false',
        description='Launch EGO-PX4 adapter'
    )

    # ---------------------------------------------------------
    # 1. Micro XRCE-DDS Agent
    # ---------------------------------------------------------

    agent_exe = shutil.which('MicroXRCEAgent')

    if agent_exe is None:
        agent_exe = shutil.which('micro-xrce-dds-agent')

    if agent_exe is None:
        raise RuntimeError(
            'Micro XRCE-DDS Agent executable not found.'
        )

    agent = ExecuteProcess(
        cmd=[
            agent_exe,
            'udp4',
            '-p',
            '8888'
        ],
        output='screen'
    )

    # ---------------------------------------------------------
    # 2. Gazebo
    # ---------------------------------------------------------

    gazebo_shell = f'''
source {quote(gz_env)}
export GZ_SIM_RESOURCE_PATH={quote(gazebo_models)}":${{GZ_SIM_RESOURCE_PATH:-}}"

exec gz sim -r -v 3 {quote(world_file)}
'''

    gazebo = ExecuteProcess(
        cmd=[
            'bash',
            '-ec',
            gazebo_shell
        ],
        output='screen',
        emulate_tty=True
    )

    # ---------------------------------------------------------
    # 3. PX4 SITL
    # ---------------------------------------------------------

    px4_shell = f'''
source {quote(gz_env)}

export GZ_SIM_RESOURCE_PATH={quote(gazebo_models)}":${{GZ_SIM_RESOURCE_PATH:-}}"

export PX4_GZ_STANDALONE=1
export PX4_GZ_WORLD=fire_rescue_demo
export PX4_SYS_AUTOSTART=4001
export PX4_SIM_MODEL=gz_x500_mid360
export PX4_GZ_MODEL_POSE="-1.4,1.3,0.15,0,0,0"

cd {quote(px4_dir)}

exec ./build/px4_sitl_default/bin/px4
'''

    px4 = ExecuteProcess(
        cmd=[
            'bash',
            '-ec',
            px4_shell
        ],
        output='screen',
        emulate_tty=True
    )

    # ---------------------------------------------------------
    # 4. Gazebo -> ROS2 bridge
    # ---------------------------------------------------------

    # code is written by cjlu_AirSport_mc_24oyld
    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[
            {
                'config_file': bridge_yaml,
                'use_sim_time': True,
            }
        ]
    )

    # ---------------------------------------------------------
    # 5. fire_sim_bridge
    # ---------------------------------------------------------

    fire_sim_bridge = Node(
        package='fire_sim_bridge',
        executable='fire_sim_bridge',
        name='fire_sim_bridge',
        output='screen',
        parameters=[
            {
                'use_sim_time': True
            }
        ]
    )

    # ---------------------------------------------------------
    # 6. EGO Planner
    #
    # SetParameter makes EGO start with sim time immediately.
    # No more manual:
    # ros2 param set ... use_sim_time true
    # ---------------------------------------------------------

    ego = GroupAction([
        SetParameter(
            name='use_sim_time',
            value=True
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                ego_launch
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
            }.items()
        )
    ])

    # ---------------------------------------------------------
    # 7. traj_server
    # ---------------------------------------------------------

    traj_server = Node(
        package='ego_planner',
        executable='traj_server',
        name='traj_server',
        output='screen',

        parameters=[
            {
                'use_sim_time': True,
                'traj_server/time_forward': 1.0,
            }
        ],

        remappings=[
            (
                'planning/bspline',
                '/drone_0_planning/bspline'
            ),
            (
                'position_cmd',
                '/drone_0_planning/pos_cmd'
            ),
        ]
    )

    # ---------------------------------------------------------
    # 8. RViz
    # ---------------------------------------------------------

    rviz = GroupAction(
        condition=IfCondition(use_rviz),
        actions=[

            SetParameter(
                name='use_sim_time',
                value=True
            ),

            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    rviz_launch
                )
            )
        ]
    )

    # ---------------------------------------------------------
    # 9. EGO -> PX4 adapter
    #
    # IMPORTANT:
    # Current version is PREVIEW ONLY.
    # It does NOT publish to PX4 control topics.
    # ---------------------------------------------------------

    adapter = Node(
        package='ego_px4_adapter',
        executable='ego_px4_adapter',
        name='ego_px4_adapter',
        output='screen',

        condition=IfCondition(use_adapter),

        parameters=[
            {
                'use_sim_time': True
            }
        ]
    )

    # ---------------------------------------------------------
    # Sequenced startup
    # ---------------------------------------------------------

    return LaunchDescription([

        declare_rviz,
        declare_adapter,

        LogInfo(
            msg='=== Fire Rescue UAV simulation starting ==='
        ),

        # t = 0
        agent,

        # t = 2 s
        TimerAction(
            period=2.0,
            actions=[
                LogInfo(msg='[2s] Starting Gazebo...'),
                gazebo
            ]
        ),

        # t = 5 s
        TimerAction(
            period=5.0,
            actions=[
                LogInfo(msg='[5s] Starting PX4 SITL...'),
                px4
            ]
        ),

        # t = 7 s
        TimerAction(
            period=7.0,
            actions=[
                LogInfo(msg='[7s] Starting ros_gz_bridge...'),
                ros_gz_bridge
            ]
        ),

        # t = 8 s
        TimerAction(
            period=8.0,
            actions=[
                LogInfo(msg='[8s] Starting fire_sim_bridge...'),
                fire_sim_bridge
            ]
        ),

        # t = 10 s
        TimerAction(
            period=10.0,
            actions=[
                LogInfo(msg='[10s] Starting EGO Planner...'),
                ego
            ]
        ),

        # t = 11 s
        TimerAction(
            period=11.0,
            actions=[
                LogInfo(msg='[11s] Starting traj_server...'),
                traj_server
            ]
        ),

        # t = 12 s
        TimerAction(
            period=12.0,
            actions=[
                LogInfo(msg='[12s] Starting RViz...'),
                rviz
            ]
        ),

        # t = 13 s
        TimerAction(
            period=13.0,
            actions=[
                LogInfo(msg='[13s] Starting EGO-PX4 adapter...'),
                adapter
            ]
        ),
    ])
