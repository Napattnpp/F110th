import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    launch_bridge_arg = DeclareLaunchArgument('launch_bridge', default_value='true')
    launch_ftg_arg = DeclareLaunchArgument('launch_ftg', default_value='false')
    launch_foxglove_arg = DeclareLaunchArgument('launch_foxglove', default_value='true')
    max_throttle_arg = DeclareLaunchArgument('max_throttle', default_value='0.15')
    use_gt_odom_arg = DeclareLaunchArgument('use_ground_truth_odom', default_value='true')

    autodrive_bridge = Node(
        package='autodrive_roboracer',
        executable='autodrive_bridge',
        name='autodrive_bridge',
        emulate_tty=True,
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_bridge')),
    )

    adapter_node = Node(
        package='autodrive_f110th_adapter',
        executable='adapter_node',
        name='autodrive_f110th_adapter',
        emulate_tty=True,
        output='screen',
        parameters=[{
            'max_throttle': LaunchConfiguration('max_throttle'),
            'use_sim_speed': True,
            'use_ground_truth_odom': LaunchConfiguration('use_ground_truth_odom'),
            'publish_odom_tf': True,
            'publish_map_tf': False,
        }],
    )

    slam_params_file = os.path.join(
        get_package_share_directory('race_bringup'),
        'config',
        'ORIN1',
        'slam',
        'f1tenth_online_async.yaml',
    )

    slam_toolbox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('slam_toolbox'),
                'launch',
                'online_async_launch.py',
            )
        ),
        launch_arguments={
            'use_sim_time': 'false',
            'slam_params_file': slam_params_file,
        }.items(),
    )

    ftg_mapper = Node(
        package='controller',
        executable='ftg_mapper',
        name='ftg_mapper',
        emulate_tty=True,
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_ftg')),
    )

    foxglove_bridge = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_foxglove')),
    )

    return LaunchDescription([
        launch_bridge_arg,
        launch_ftg_arg,
        launch_foxglove_arg,
        max_throttle_arg,
        use_gt_odom_arg,
        autodrive_bridge,
        adapter_node,
        slam_toolbox_launch,
        ftg_mapper,
        foxglove_bridge,
    ])
