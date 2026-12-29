import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, EnvironmentVariable, PythonExpression
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node

def get_launch_source(package_name, base_name):
    try:
        pkg_share = get_package_share_directory(package_name)
    except Exception:
        return None
    py_path = os.path.join(pkg_share, 'launch', f"{base_name}.py")
    xml_path = os.path.join(pkg_share, 'launch', f"{base_name}.xml")
    if os.path.exists(py_path):
        return AnyLaunchDescriptionSource(py_path)
    elif os.path.exists(xml_path):
        return AnyLaunchDescriptionSource(xml_path)
    return AnyLaunchDescriptionSource(py_path)

def package_exists(package_name):
    try:
        get_package_share_directory(package_name)
    except Exception:
        return False
    return True

def generate_launch_description():
    pkg_bringup = get_package_share_directory('race_bringup')

    # Arguments read directly from environment or explicit defaults
    racecar_version_arg = DeclareLaunchArgument(
        'racecar_version',
        default_value=os.environ.get('RACECAR_VERSION', 'ORIN1'),
        description='Hardware profile directory under race_bringup/config/ (e.g. ORIN1, SIM)'
    )
    map_name_arg = DeclareLaunchArgument(
        'map_name',
        default_value='ifac_roboracer',
        description='Map target path (e.g. ifac_roboracer or rectangle1)'
    )
    sim_arg = DeclareLaunchArgument(
        'sim',
        default_value='false',
        description='True/False if you want to run simulation'
    )
    num_agent_arg = DeclareLaunchArgument(
        'num_agent',
        default_value='',
        description='Override number of simulated agents in sim mode (1 or 2)'
    )
    opp_speed_scale_arg = DeclareLaunchArgument(
        'opp_speed_scale',
        default_value='',
        description='Optional override for opp_driver speed_scale (defaults to SIM/sim.yaml)'
    )
    opp_traj_type_arg = DeclareLaunchArgument(
        'opp_traj_type',
        default_value='',
        description='Optional override for opp_driver traj_type (defaults to SIM/sim.yaml)'
    )
    ego_start_s_arg = DeclareLaunchArgument(
        'ego_start_s',
        default_value='',
        description='Optional Frenet s [m] to spawn ego car for targeted sector testing'
    )
    opp_start_s_arg = DeclareLaunchArgument(
        'opp_start_s',
        default_value='',
        description='Optional Frenet s [m] to spawn opponent car for targeted sector testing'
    )
    oracle_arg = DeclareLaunchArgument(
        'oracle',
        default_value='false',
        description='Independent oracle mode: publish Gym ground-truth obstacles to /perception/fake_obstacles'
    )
    realistic_arg = DeclareLaunchArgument(
        'realistic',
        default_value='false',
        description='Enable ORIN1-calibrated realistic Sim2Real profile (delay, slew, LiDAR noise/dropout, AMCL jitter, friction)'
    )
    sim_preset_arg = DeclareLaunchArgument(
        'sim_preset',
        default_value='medium',
        description='Named Sim2Real digital-twin preset when realistic:=true: slippery | medium | grippy (case-insensitive)'
    )
    sim_seed_arg = DeclareLaunchArgument(
        'sim_seed',
        default_value='',
        description='Optional RNG seed override for deterministic or domain-randomized simulation'
    )
    sim_mu_arg = DeclareLaunchArgument(
        'sim_mu',
        default_value='',
        description='Optional tire friction coefficient override (overrides preset mu; default medium=0.72 when realistic:=true)'
    )
    sim_wall_shift_m_arg = DeclareLaunchArgument(
        'sim_wall_shift_m',
        default_value='0.0',
        description='Opt-in kicked-wall stress mode: inward wall shift [m] in Gym occupancy map only (0.0 = disabled)'
    )
    sim_wall_shift_s_arg = DeclareLaunchArgument(
        'sim_wall_shift_s',
        default_value='-1.0',
        description='Target Frenet s [m] center for kicked-wall shift (-1.0 = auto-pick highest |kappa| corner)'
    )
    sim_wall_shift_len_m_arg = DeclareLaunchArgument(
        'sim_wall_shift_len_m',
        default_value='3.0',
        description='Arc length [m] of kicked-wall shifted sector'
    )
    sim_wall_shift_side_arg = DeclareLaunchArgument(
        'sim_wall_shift_side',
        default_value='outer',
        description='Which wall to shift inward: outer | left | right'
    )
    opp_avoid_obstacles_arg = DeclareLaunchArgument(
        'opp_avoid_obstacles',
        default_value='true',
        description='Enable reactive /opp_scan obstacle avoidance in opp_driver'
    )
    localize_arg = DeclareLaunchArgument(
        'localize',
        default_value='true',
        description='Whether to run absolute map-based localization node'
    )
    localize_method_arg = DeclareLaunchArgument(
        'localize_method',
        default_value='amcl',
        description="Localization method: 'amcl' (Adaptive Monte Carlo) / 'pf' (Particle Filter) / 'cartographer'"
    )

    trajectory_type_arg = DeclareLaunchArgument(
        'trajectory_type',
        default_value='minimum_curvature',
        description='Type of trajectory to publish on /global_waypoints: minimum_curvature, shortest_path, centerline'
    )

    # Configuration files path
    sllidar_s1_config = os.path.join(pkg_bringup, 'config', 'sllidar_s1.yaml')
    mux_config = os.path.join(pkg_bringup, 'config', 'mux.yaml')
    joy_teleop_config = PathJoinSubstitution([pkg_bringup, 'config', LaunchConfiguration('racecar_version'), 'joy_teleop.yaml'])
    vesc_config = PathJoinSubstitution([pkg_bringup, 'config', LaunchConfiguration('racecar_version'), 'vesc.yaml'])
    icm20948_config = PathJoinSubstitution([pkg_bringup, 'config', LaunchConfiguration('racecar_version'), 'icm20948.yaml'])
    l1_params = PathJoinSubstitution([
        pkg_bringup, 'config',
        PythonExpression(["'SIM' if '", LaunchConfiguration('sim'), "'.lower() in ('true', '1') else '", LaunchConfiguration('racecar_version'), "'"]),
        'l1_params.yaml'
    ])
    ekf_config = os.path.join(pkg_bringup, 'config', 'ekf.yaml')

    # Path to map directory
    map_path = PathJoinSubstitution([pkg_bringup, 'maps', LaunchConfiguration('map_name')])

    localize_bool_for_state_estimation = PythonExpression([
        "'True' if '", LaunchConfiguration('localize'), "'.lower() in ['true', '1'] and '", LaunchConfiguration('localize_method'), "' == 'cartographer' else 'False'"
    ])

    # 1. On Sim (sim is True)
    sim_actions = []
    f1tenth_gym_source = get_launch_source('race_bringup', 'gym_bridge_launch')
    if f1tenth_gym_source is not None:
        sim_actions.append(
            IncludeLaunchDescription(
                f1tenth_gym_source,
                launch_arguments={
                    'map_name': LaunchConfiguration('map_name'),
                    'num_agent': LaunchConfiguration('num_agent'),
                    'opp_speed_scale': LaunchConfiguration('opp_speed_scale'),
                    'opp_traj_type': LaunchConfiguration('opp_traj_type'),
                    'opp_avoid_obstacles': LaunchConfiguration('opp_avoid_obstacles'),
                    'ego_start_s': LaunchConfiguration('ego_start_s'),
                    'opp_start_s': LaunchConfiguration('opp_start_s'),
                    'oracle': LaunchConfiguration('oracle'),
                    'realistic': LaunchConfiguration('realistic'),
                    'sim_preset': LaunchConfiguration('sim_preset'),
                    'sim_seed': LaunchConfiguration('sim_seed'),
                    'sim_mu': LaunchConfiguration('sim_mu'),
                    'sim_wall_shift_m': LaunchConfiguration('sim_wall_shift_m'),
                    'sim_wall_shift_s': LaunchConfiguration('sim_wall_shift_s'),
                    'sim_wall_shift_len_m': LaunchConfiguration('sim_wall_shift_len_m'),
                    'sim_wall_shift_side': LaunchConfiguration('sim_wall_shift_side'),
                }.items()
            )
        )
    frenet_odom_source = get_launch_source('frenet_odom_republisher', 'frenet_odom_republisher_launch')
    if frenet_odom_source is not None:
        sim_actions.append(
            IncludeLaunchDescription(frenet_odom_source)
        )

    sim_group = GroupAction(
        condition=IfCondition(LaunchConfiguration('sim')),
        actions=sim_actions
    )

    # 2. On Physical System (sim is False)
    physical_actions = []
    bringup_source = get_launch_source('f1tenth_stack', 'bringup_launch')
    if bringup_source is not None:
        physical_actions.append(
            IncludeLaunchDescription(
                bringup_source,
                launch_arguments={
                    'joy_config': joy_teleop_config,
                    'vesc_config': vesc_config,
                    'sllidar_s1_config': sllidar_s1_config,
                    'mux_config': mux_config,
                    'icm20948_config': icm20948_config
                }.items()
            )
        )
    state_estimation_source = get_launch_source('state_estimation', 'state_estimation_launch')
    if state_estimation_source is not None:
        physical_actions.append(
            IncludeLaunchDescription(
                state_estimation_source,
                launch_arguments={
                    'racecar_version': LaunchConfiguration('racecar_version'),
                    'mapping_bool': 'False',
                    'map_name': LaunchConfiguration('map_name'),
                    'frenet_bool': 'True',
                    'slam_config_path': PathJoinSubstitution([pkg_bringup, 'config', LaunchConfiguration('racecar_version'), 'slam']),
                    'localize_bool': localize_bool_for_state_estimation,
                    'ekf_config': ekf_config
                }.items()
            )
        )

    # 4. AMCL Localization (Conditional on localize == True and localize_method == amcl)
    amcl_source = get_launch_source('race_bringup', 'amcl_launch')
    amcl_group = GroupAction(
        condition=IfCondition(PythonExpression(["'", LaunchConfiguration('localize'), "'.lower() in ['true', '1'] and '", LaunchConfiguration('localize_method'), "' == 'amcl'"])),
        actions=[
            IncludeLaunchDescription(
                amcl_source,
                launch_arguments={
                    'map_name': LaunchConfiguration('map_name'),
                    'use_sim_time': LaunchConfiguration('sim')
                }.items()
            )
        ]
    )
    physical_actions.append(amcl_group)

    # 5. Particle Filter Localization (Conditional on localize == True and localize_method == pf / particle_filter)
    pf_source = get_launch_source('particle_filter', 'localize_launch')
    if pf_source is not None:
        pf_group = GroupAction(
            condition=IfCondition(PythonExpression(["'", LaunchConfiguration('localize'), "'.lower() in ['true', '1'] and '", LaunchConfiguration('localize_method'), "'.lower() in ['pf', 'particle_filter']"])),
            actions=[
                IncludeLaunchDescription(
                    pf_source,
                    launch_arguments={
                        'localize_config': os.path.join(pkg_bringup, 'config', 'localize.yaml'),
                        'map_yaml_path': PathJoinSubstitution([map_path, 'clean', PythonExpression(["'", LaunchConfiguration('map_name'), ".yaml'"])]),
                        'use_sim_time': LaunchConfiguration('sim')
                    }.items()
                )
            ]
        )
        physical_actions.append(pf_group)


    physical_group = GroupAction(
        condition=UnlessCondition(LaunchConfiguration('sim')),
        actions=physical_actions
    )

    # 3. Common nodes & launches
    global_parameters_node = Node(
        package='race_bringup',
        executable='global_parameter_node',
        name='global_parameters',
        output='screen',
        parameters=[
            l1_params,
            {
                'racecar_version': LaunchConfiguration('racecar_version'),
                'sim': LaunchConfiguration('sim'),
                'map_path': map_path,
                'use_sim_time': LaunchConfiguration('sim')
            }
        ]
    )

    global_trajectory_pub = IncludeLaunchDescription(
        get_launch_source('global_planner', 'global_trajectory_publisher_launch'),
        launch_arguments={
            'map_path': map_path,
            'trajectory_type': LaunchConfiguration('trajectory_type')
        }.items()
    )

    sector_tuner_node = Node(
        package='sector_tuner',
        executable='sector_tuner',
        name='sector_tuner',
        output='screen',
        parameters=[
            PathJoinSubstitution([map_path, 'waypoints', 'speed_scaling.yaml'])
        ]
    )

    optional_nodes = []
    if package_exists('lap_analyser'):
        optional_nodes.append(
            Node(
                package='lap_analyser',
                executable='lap_analyser',
                name='lap_analyser',
                output='screen'
            )
        )

    if package_exists('joy_combo_node'):
        joy_combo_config = PathJoinSubstitution([
            FindPackageShare('joy_combo_node'), 'config', 'joy_combo_params.yaml'
        ])
        optional_nodes.append(
            Node(
                package='joy_combo_node',
                executable='joy_combo_node',
                name='joy_combo_node',
                output='screen',
                parameters=[joy_combo_config]
            )
        )

    return LaunchDescription([
        racecar_version_arg,
        map_name_arg,
        sim_arg,
        localize_arg,
        localize_method_arg,
        trajectory_type_arg,
        num_agent_arg,
        opp_speed_scale_arg,
        opp_traj_type_arg,
        ego_start_s_arg,
        opp_start_s_arg,
        oracle_arg,
        realistic_arg,
        sim_preset_arg,
        sim_seed_arg,
        sim_mu_arg,
        sim_wall_shift_m_arg,
        sim_wall_shift_s_arg,
        sim_wall_shift_len_m_arg,
        sim_wall_shift_side_arg,
        opp_avoid_obstacles_arg,
        sim_group,
        physical_group,
        global_parameters_node,
        global_trajectory_pub,
        sector_tuner_node,
        *optional_nodes
    ])

