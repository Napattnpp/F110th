from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    max_throttle_arg = DeclareLaunchArgument('max_throttle', default_value='0.45')
    use_sim_speed_arg = DeclareLaunchArgument('use_sim_speed', default_value='true')
    use_gt_odom_arg = DeclareLaunchArgument('use_ground_truth_odom', default_value='false')
    publish_odom_tf_arg = DeclareLaunchArgument('publish_odom_tf', default_value='true')
    publish_map_tf_arg = DeclareLaunchArgument('publish_map_tf', default_value='true')
    launch_bridge_arg = DeclareLaunchArgument('launch_bridge', default_value='true')
    launch_ftg_arg = DeclareLaunchArgument('launch_ftg', default_value='false')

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
            'use_sim_speed': LaunchConfiguration('use_sim_speed'),
            'use_ground_truth_odom': LaunchConfiguration('use_ground_truth_odom'),
            'publish_odom_tf': LaunchConfiguration('publish_odom_tf'),
            'publish_map_tf': LaunchConfiguration('publish_map_tf'),
        }],
    )

    ftg_mapper = Node(
        package='controller',
        executable='ftg_mapper',
        name='ftg_mapper',
        emulate_tty=True,
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_ftg')),
    )

    return LaunchDescription([
        max_throttle_arg,
        use_sim_speed_arg,
        use_gt_odom_arg,
        publish_odom_tf_arg,
        publish_map_tf_arg,
        launch_bridge_arg,
        launch_ftg_arg,
        autodrive_bridge,
        adapter_node,
        ftg_mapper,
    ])
