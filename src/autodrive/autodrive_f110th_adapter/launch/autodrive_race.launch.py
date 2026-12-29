import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _get_launch_source(package_name: str, base_name: str) -> AnyLaunchDescriptionSource:
    pkg_share = get_package_share_directory(package_name)
    py_path = os.path.join(pkg_share, 'launch', f'{base_name}.py')
    xml_path = os.path.join(pkg_share, 'launch', f'{base_name}.xml')
    return AnyLaunchDescriptionSource(py_path if os.path.exists(py_path) else xml_path)


def generate_launch_description():
    pkg_bringup = get_package_share_directory('race_bringup')

    map_name_arg = DeclareLaunchArgument('map_name', default_value='ifac_roboracer')
    trajectory_type_arg = DeclareLaunchArgument('trajectory_type', default_value='minimum_curvature')
    mode_arg = DeclareLaunchArgument('mode', default_value='tt', description='Racing mode: tt | h2h')
    ctrl_algo_arg = DeclareLaunchArgument('ctrl_algo', default_value='LATTICE')
    localize_arg = DeclareLaunchArgument('localize', default_value='false')
    oracle_arg = DeclareLaunchArgument('oracle', default_value='false')
    max_throttle_arg = DeclareLaunchArgument('max_throttle', default_value='0.25')
    launch_bridge_arg = DeclareLaunchArgument('launch_bridge', default_value='true')
    launch_foxglove_arg = DeclareLaunchArgument('launch_foxglove', default_value='true')

    not_localize_bool = ParameterValue(
        PythonExpression(["'", LaunchConfiguration('localize'), "'.lower() not in ('true', '1')"]),
        value_type=bool,
    )
    map_path = PathJoinSubstitution([pkg_bringup, 'maps', LaunchConfiguration('map_name')])
    l1_params = os.path.join(pkg_bringup, 'config', 'SIM', 'l1_params.yaml')
    ekf_config = os.path.join(pkg_bringup, 'config', 'ekf.yaml')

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
            'use_ground_truth_odom': not_localize_bool,
            'publish_odom_tf': not_localize_bool,
            'publish_map_tf': not_localize_bool,
        }],
    )

    global_parameters_node = Node(
        package='race_bringup',
        executable='global_parameter_node',
        name='global_parameters',
        output='screen',
        parameters=[
            l1_params,
            {
                'racecar_version': 'SIM',
                'sim': True,
                'map_path': map_path,
                'use_sim_time': False,
            },
        ],
    )

    global_trajectory_pub = IncludeLaunchDescription(
        _get_launch_source('global_planner', 'global_trajectory_publisher_launch'),
        launch_arguments={
            'map_path': map_path,
            'trajectory_type': LaunchConfiguration('trajectory_type'),
        }.items(),
    )

    sector_tuner_node = Node(
        package='sector_tuner',
        executable='sector_tuner',
        name='sector_tuner',
        output='screen',
        parameters=[
            PathJoinSubstitution([map_path, 'waypoints', 'speed_scaling.yaml']),
        ],
    )

    # Ground-truth IPS mode (localize:=false): frenet_odom_republisher bridges /ego_racecar/odom -> /car_state/{odom,frenet/odom}
    gt_odom_group = GroupAction(
        condition=UnlessCondition(LaunchConfiguration('localize')),
        actions=[
            IncludeLaunchDescription(
                _get_launch_source('frenet_odom_republisher', 'frenet_odom_republisher_launch')
            ),
        ],
    )

    # Realistic AMCL + EKF localization mode (localize:=true)
    localize_group = GroupAction(
        condition=IfCondition(LaunchConfiguration('localize')),
        actions=[
            Node(
                package='robot_localization',
                executable='ekf_node',
                name='ekf_filter_node',
                output='screen',
                parameters=[ekf_config, {'use_sim_time': False}],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_bringup, 'launch', 'amcl_launch.py')
                ),
                launch_arguments={
                    'map_name': LaunchConfiguration('map_name'),
                    'use_sim_time': 'false',
                }.items(),
            ),
            Node(
                package='state_estimation',
                executable='carstate_node',
                name='carstate_node',
                output='screen',
                remappings=[('/odom_out', '/car_state/odom')],
                parameters=[{'frenet_bool': True, 'use_sim_time': False}],
            ),
        ],
    )

    # Racing stack: timetrials (mode==tt) or head_to_head (mode==h2h)
    tt_group = GroupAction(
        condition=IfCondition(PythonExpression(["'", LaunchConfiguration('mode'), "' == 'tt'"])),
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_bringup, 'launch', 'timetrials_launch.py')
                ),
                launch_arguments={
                    'sim': 'true',
                    'ctrl_algo': LaunchConfiguration('ctrl_algo'),
                }.items(),
            ),
        ],
    )

    h2h_group = GroupAction(
        condition=IfCondition(PythonExpression(["'", LaunchConfiguration('mode'), "' == 'h2h'"])),
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_bringup, 'launch', 'head_to_head_launch.py')
                ),
                launch_arguments={
                    'sim': 'true',
                    'ctrl_algo': LaunchConfiguration('ctrl_algo'),
                    'oracle': LaunchConfiguration('oracle'),
                }.items(),
            ),
        ],
    )

    foxglove_bridge = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_foxglove')),
    )

    return LaunchDescription([
        map_name_arg,
        trajectory_type_arg,
        mode_arg,
        ctrl_algo_arg,
        localize_arg,
        oracle_arg,
        max_throttle_arg,
        launch_bridge_arg,
        launch_foxglove_arg,
        autodrive_bridge,
        adapter_node,
        global_parameters_node,
        global_trajectory_pub,
        sector_tuner_node,
        gt_odom_group,
        localize_group,
        tt_group,
        h2h_group,
        foxglove_bridge,
    ])
