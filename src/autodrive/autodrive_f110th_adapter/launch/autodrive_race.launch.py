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
    pkg_adapter = get_package_share_directory('autodrive_f110th_adapter')

    map_name_arg = DeclareLaunchArgument('map_name', default_value='autodrive1')
    trajectory_type_arg = DeclareLaunchArgument('trajectory_type', default_value='minimum_curvature')
    mode_arg = DeclareLaunchArgument('mode', default_value='tt', description='Racing mode: tt | h2h')
    ctrl_algo_arg = DeclareLaunchArgument('ctrl_algo', default_value='LATTICE')
    localize_arg = DeclareLaunchArgument('localize', default_value='false')
    localizer_arg = DeclareLaunchArgument('localizer', default_value='synpf', description='Localizer when localize:=true: synpf | amcl')
    oracle_arg = DeclareLaunchArgument('oracle', default_value='false')
    max_throttle_arg = DeclareLaunchArgument('max_throttle', default_value='0.25')
    launch_bridge_arg = DeclareLaunchArgument('launch_bridge', default_value='true')
    launch_foxglove_arg = DeclareLaunchArgument('launch_foxglove', default_value='true')
    virtual_obstacles_arg = DeclareLaunchArgument('virtual_obstacles_json', default_value='')
    ghost_opponent_arg = DeclareLaunchArgument('ghost_opponent_enable', default_value='false')
    ghost_speed_arg = DeclareLaunchArgument('ghost_opponent_speed_scale', default_value='0.45')
    ghost_start_s_arg = DeclareLaunchArgument('ghost_opponent_start_s', default_value='8.0')
    stress_arg = DeclareLaunchArgument('stress_enable', default_value='false')
    stress_delay_arg = DeclareLaunchArgument('stress_delay_ms', default_value='35.0')
    stress_dropout_arg = DeclareLaunchArgument('stress_lidar_dropout', default_value='0.05')

    localize_bool = ParameterValue(
        PythonExpression(["'", LaunchConfiguration('localize'), "'.lower() in ('true', '1')"]),
        value_type=bool,
    )
    not_localize_bool = ParameterValue(
        PythonExpression(["'", LaunchConfiguration('localize'), "'.lower() not in ('true', '1')"]),
        value_type=bool,
    )
    ghost_bool = ParameterValue(
        PythonExpression(["'", LaunchConfiguration('ghost_opponent_enable'), "'.lower() in ('true', '1')"]),
        value_type=bool,
    )
    stress_bool = ParameterValue(
        PythonExpression(["'", LaunchConfiguration('stress_enable'), "'.lower() in ('true', '1')"]),
        value_type=bool,
    )
    map_path = PathJoinSubstitution([pkg_bringup, 'maps', LaunchConfiguration('map_name')])
    map_yaml_clean = PathJoinSubstitution([
        pkg_bringup, 'maps', LaunchConfiguration('map_name'), 'clean',
        PythonExpression(["'", LaunchConfiguration('map_name'), "' + '.yaml'"]),
    ])
    l1_params = os.path.join(pkg_bringup, 'config', 'SIM', 'l1_params.yaml')
    ekf_config = os.path.join(pkg_bringup, 'config', 'ekf.yaml')
    amcl_config = os.path.join(pkg_adapter, 'config', 'amcl_autodrive.yaml')
    synpf_config = os.path.join(pkg_adapter, 'config', 'synpf_autodrive.yaml')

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
            'use_sim_speed': not_localize_bool,
            'use_ground_truth_odom': not_localize_bool,
            'auto_init_amcl': localize_bool,
            'publish_odom_tf': not_localize_bool,
            'publish_map_tf': not_localize_bool,
            'virtual_obstacles_json': ParameterValue(
                LaunchConfiguration('virtual_obstacles_json'), value_type=str
            ),
            'ghost_opponent_enable': ghost_bool,
            'ghost_opponent_speed_scale': LaunchConfiguration('ghost_opponent_speed_scale'),
            'ghost_opponent_start_s': LaunchConfiguration('ghost_opponent_start_s'),
            'stress_enable': stress_bool,
            'stress_delay_ms': LaunchConfiguration('stress_delay_ms'),
            'stress_lidar_dropout': LaunchConfiguration('stress_lidar_dropout'),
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

    # Realistic localization mode (localize:=true): EKF + (AMCL or SynPF) + carstate_node
    use_amcl_cond = IfCondition(PythonExpression([
        "'", LaunchConfiguration('localize'), "'.lower() in ('true', '1') and '",
        LaunchConfiguration('localizer'), "'.lower() == 'amcl'",
    ]))
    use_synpf_cond = IfCondition(PythonExpression([
        "'", LaunchConfiguration('localize'), "'.lower() in ('true', '1') and '",
        LaunchConfiguration('localizer'), "'.lower() == 'synpf'",
    ]))

    localize_group = GroupAction(
        condition=IfCondition(LaunchConfiguration('localize')),
        actions=[
            Node(
                package='state_estimation',
                executable='lidar_odom_node',
                name='lidar_odom_node',
                output='screen',
                parameters=[{'laser_offset_x': 0.2733, 'use_sim_time': False}],
            ),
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
                condition=use_amcl_cond,
                launch_arguments={
                    'map_name': LaunchConfiguration('map_name'),
                    'params_file': amcl_config,
                    'use_sim_time': 'false',
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(get_package_share_directory('particle_filter'), 'launch', 'localize_launch.py')
                ),
                condition=use_synpf_cond,
                launch_arguments={
                    'localize_config': synpf_config,
                    'map_yaml_path': map_yaml_clean,
                    'use_sim_time': 'false',
                }.items(),
            ),
            Node(
                package='state_estimation',
                executable='carstate_node',
                name='carstate_node',
                output='screen',
                remappings=[
                    ('/early_fusion/odom', '/odometry/filtered'),
                    ('/odom_out', '/car_state/odom'),
                ],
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
        localizer_arg,
        oracle_arg,
        max_throttle_arg,
        launch_bridge_arg,
        launch_foxglove_arg,
        virtual_obstacles_arg,
        ghost_opponent_arg,
        ghost_speed_arg,
        ghost_start_s_arg,
        stress_arg,
        stress_delay_arg,
        stress_dropout_arg,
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
