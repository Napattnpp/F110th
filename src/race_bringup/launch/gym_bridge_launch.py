# MIT License

# Copyright (c) 2020 Hongrui Zheng

# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:

# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.

# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

import os
import pathlib
import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, SetLaunchConfiguration, OpaqueFunction
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def _resolve_yaml_path(base_path: pathlib.Path) -> pathlib.Path:
    if base_path.suffix in ('.yaml', '.yml'):
        return base_path
    candidates = (
        base_path.with_suffix('.yaml'),
        base_path.with_suffix('.yml'),
        base_path.parent / f"{base_path.stem}_map.yaml",
    )
    for candidate in candidates:
        if candidate.exists():
            return candidate
    return base_path.with_suffix('.yaml')


def _find_repo_root() -> pathlib.Path:
    curr = pathlib.Path(__file__).resolve().parent
    for _ in range(10):
        if (curr / 'assets' / 'maps').exists() or (curr / '.git').exists():
            return curr
        if curr.parent == curr:
            break
        curr = curr.parent

    cwd = pathlib.Path.cwd()
    for _ in range(10):
        if (cwd / 'assets' / 'maps').exists() or (cwd / '.git').exists():
            return cwd
        if cwd.parent == cwd:
            break
        cwd = cwd.parent

    return pathlib.Path.cwd()


def _resolve_map_yaml_path(map_path: str, package_share: str) -> pathlib.Path:
    p = pathlib.Path(map_path)
    if p.exists() or _resolve_yaml_path(p).exists():
        return _resolve_yaml_path(p).resolve()

    repo_root = _find_repo_root()
    map_name = p.stem if p.suffix in ('.yaml', '.yml') else p.name
    candidates = [
        p,
        repo_root / 'assets' / 'maps' / map_name / 'clean' / f'{map_name}.yaml',
        repo_root / 'assets' / 'maps' / map_path / 'clean' / f'{map_name}.yaml',
        repo_root / 'assets' / 'maps' / map_name / f'{map_name}.yaml',
        pathlib.Path(package_share) / 'maps' / map_name / 'clean' / f'{map_name}.yaml',
        pathlib.Path(package_share) / 'maps' / map_name / f'{map_name}.yaml',
        pathlib.Path(package_share) / map_path,
    ]
    for cand in candidates:
        cand_yaml = _resolve_yaml_path(cand)
        if cand_yaml.exists():
            return cand_yaml.resolve()

    raise FileNotFoundError(
        f"[ADR-005 Fail-Fast] Could not resolve clean map yaml for '{map_path}'.\n"
        f"Searched candidates:\n" + "\n".join(f"  - {c}" for c in candidates)
    )

def launch_setup(context, *args, **kwargs):
    ld = LaunchDescription()
    sim_profile = LaunchConfiguration('sim_profile').perform(context)
    package_share = get_package_share_directory('race_bringup')
    gym_share = get_package_share_directory('f1tenth_gym_ros')
    config = os.path.join(package_share, 'config', sim_profile, 'sim.yaml')
    with open(config, 'r') as config_file:
        config_dict = yaml.safe_load(config_file)
    bridge_params = config_dict.get('bridge', config_dict.get('/**'))['ros__parameters']
    num_agent_arg = LaunchConfiguration('num_agent').perform(context).strip()
    num_agent = int(num_agent_arg) if num_agent_arg else int(bridge_params['num_agent'])
    has_opp = num_agent > 1
    oracle_arg_val = LaunchConfiguration('oracle').perform(context).strip().lower()
    oracle_mode = oracle_arg_val in ('true', '1')
    realistic_arg_val = LaunchConfiguration('realistic').perform(context).strip().lower()
    realistic_sim = realistic_arg_val in ('true', '1')
    sim_preset_str = LaunchConfiguration('sim_preset').perform(context).strip().lower()
    sim_seed_str = LaunchConfiguration('sim_seed').perform(context).strip()
    sim_mu_str = LaunchConfiguration('sim_mu').perform(context).strip()
    sim_wall_shift_m_str = LaunchConfiguration('sim_wall_shift_m').perform(context).strip()
    sim_wall_shift_s_str = LaunchConfiguration('sim_wall_shift_s').perform(context).strip()
    sim_wall_shift_len_str = LaunchConfiguration('sim_wall_shift_len_m').perform(context).strip()
    sim_wall_shift_side_str = LaunchConfiguration('sim_wall_shift_side').perform(context).strip()
    teleop = bridge_params['kb_teleop']
    use_sim_time = bridge_params['use_sim_time']
    map_yaml_path_str = LaunchConfiguration('map_yaml_path').perform(context)
    map_name_str = LaunchConfiguration('map_name').perform(context)
    map_input = map_yaml_path_str if map_yaml_path_str else map_name_str
    if map_input:
        map_yaml_path = _resolve_map_yaml_path(map_input, package_share)
    else:
        map_path = bridge_params['map_path']
        map_yaml_path = _resolve_map_yaml_path(map_path, package_share)
    foxglove_config = config_dict.get('foxglove', {})
    if 'ros__parameters' in foxglove_config:
        foxglove_config = foxglove_config['ros__parameters']
    open_foxglove_default = str(foxglove_config.get('open_foxglove', True)).lower()
    foxglove_target_default = str(foxglove_config.get('target', 'browser')).lower()
    if foxglove_target_default not in ('browser', 'studio'):
        raise ValueError("config/foxglove/target must be either 'browser' or 'studio'.")

    # Auto-resolve initial pose from track raceline/centerline if default (0, 0)
    sx = float(bridge_params.get('sx', 0.0))
    sy = float(bridge_params.get('sy', 0.0))
    stheta = float(bridge_params.get('stheta', 0.0))
    sx1 = float(bridge_params.get('sx1', 40.0))
    sy1 = float(bridge_params.get('sy1', 0.0))
    stheta1 = float(bridge_params.get('stheta1', 0.0))
    ego_start_s_str = LaunchConfiguration('ego_start_s').perform(context).strip()
    opp_start_s_str = LaunchConfiguration('opp_start_s').perform(context).strip()
    if (sx == 0.0 and sy == 0.0) or ego_start_s_str or opp_start_s_str:
        map_parent = map_yaml_path.parent
        # Try clean/../waypoints or clean/../raceline or map_dir
        map_dirs = [map_parent.parent, map_parent]
        candidates = []
        for md in map_dirs:
            candidates.extend(list((md / 'raceline').glob('*.csv')))
            candidates.extend(list((md / 'waypoints').glob('*raceline*.csv')))
            candidates.extend(list((md / 'centerline').glob('*.csv')))
            candidates.extend(list(md.glob('*.csv')))
        for c in candidates:
            if c.exists():
                try:
                    pts = []
                    with open(c, 'r') as cf:
                        for line in cf:
                            line = line.strip()
                            if line.startswith('#') or not line or 'x_m' in line:
                                continue
                            parts = [p.strip() for p in (line.split(';') if ';' in line else line.split(','))]
                            if len(parts) >= 4:
                                pts.append((float(parts[0]), float(parts[1]), float(parts[2]), float(parts[3])))
                    if pts:
                        if ego_start_s_str:
                            target_s = float(ego_start_s_str)
                            ego_idx = min(range(len(pts)), key=lambda i: abs(pts[i][0] - target_s))
                        else:
                            ego_idx = 0
                        _, sx, sy, stheta = pts[ego_idx]
                        if has_opp and len(pts) > 1:
                            if opp_start_s_str:
                                target_os = float(opp_start_s_str)
                                opp_idx = min(range(len(pts)), key=lambda i: abs(pts[i][0] - target_os))
                            else:
                                opp_idx = (ego_idx + 60) % len(pts)
                            _, sx1, sy1, stheta1 = pts[opp_idx]
                        break
                except Exception:
                    pass

    maps_root = _find_repo_root() / 'assets' / 'maps'
    try:
        sim_map_name = map_yaml_path.parent.parent.relative_to(maps_root).as_posix()
    except ValueError:
        sim_map_name = map_yaml_path.parent.parent.name

    bridge_overrides = {
        'use_sim_time': False,  # Always use real time for the bridge node
        'use_sim_time_bridge': use_sim_time, # Whether to internally use and publish sim time
        'map_path': str(map_yaml_path.with_suffix('')),
        'sim_map_name': sim_map_name,
        'oracle_mode': oracle_mode,
        'realistic_sim': realistic_sim,
        'num_agent': num_agent,
        'sx': sx,
        'sy': sy,
        'stheta': stheta,
        'sx1': sx1,
        'sy1': sy1,
        'stheta1': stheta1,
    }
    if realistic_sim:
        bridge_overrides['sim_preset'] = sim_preset_str if sim_preset_str else 'medium'
        # Clear SIM/sim.yaml's ideal lidar_noise_std (0.01) so gym_bridge resolves it from sim_preset
        bridge_overrides['lidar_noise_std'] = -1.0
    if sim_seed_str:
        bridge_overrides['sim_seed'] = int(sim_seed_str)
    if sim_mu_str:
        bridge_overrides['sim_mu'] = float(sim_mu_str)
    if sim_wall_shift_m_str:
        bridge_overrides['sim_wall_shift_m'] = float(sim_wall_shift_m_str)
    if sim_wall_shift_s_str:
        bridge_overrides['sim_wall_shift_s'] = float(sim_wall_shift_s_str)
    if sim_wall_shift_len_str:
        bridge_overrides['sim_wall_shift_len_m'] = float(sim_wall_shift_len_str)
    if sim_wall_shift_side_str:
        bridge_overrides['sim_wall_shift_side'] = sim_wall_shift_side_str

    bridge_node = Node(
        package='f1tenth_gym_ros',
        executable='gym_bridge',
        name='bridge',
        parameters=[config, bridge_overrides], 
    )
    foxglove_host = LaunchConfiguration('foxglove_host')
    foxglove_port = LaunchConfiguration('foxglove_port')
    foxglove_app_url = LaunchConfiguration('foxglove_app_url')
    open_foxglove = LaunchConfiguration('open_foxglove')
    foxglove_target = LaunchConfiguration('foxglove_target')
    foxglove_open_url = LaunchConfiguration('foxglove_open_url')
    foxglove_ws_url_parts = ['ws://', foxglove_host, ':', foxglove_port]
    foxglove_layout = LaunchConfiguration('foxglove_layout')

    foxglove_bridge_node = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        parameters=[{'port': foxglove_port}],
        output='screen',
    )
    foxglove_open = ExecuteProcess(
        cmd=['xdg-open', foxglove_open_url],
        condition=IfCondition(open_foxglove),
        output='screen',
    )
    foxglove_log = LogInfo(msg=['\033[34mFoxglove app: ', foxglove_app_url, '\033[0m'])
    foxglove_ws_log = LogInfo(msg=['\033[34mFoxglove WebSocket: '] + foxglove_ws_url_parts + ['\033[0m'])
    foxglove_target_log = LogInfo(msg=['\033[34mFoxglove target: ', foxglove_target, '\033[0m'])
    foxglove_layout_log = LogInfo(msg=['\033[34mFoxglove layout: ', foxglove_layout, '\033[0m'])

    with open(map_yaml_path, 'r') as file:
        map_yaml = yaml.safe_load(file)
    scale = bridge_params['scale']
    map_yaml['resolution'] *= scale
    origin = map_yaml['origin']
    scaled_origin = (
        origin[0] * scale,
        origin[1] * scale,
        origin[2],
    )
    map_yaml['origin'] = scaled_origin
    image_field = map_yaml.get('image')
    if not image_field:
        raise ValueError('map yaml is missing image field')
    image_path = pathlib.Path(image_field)
    if not image_path.is_absolute():
        image_path = map_yaml_path.parent / image_path
    map_img_ext = image_path.suffix
    map_yaml['image'] = 'scaled_map' + map_img_ext

    temp_yaml_path = None
    # Create a temporary directory to store the scaled map yaml and image
    # Create a temporary directory to store the scaled map yaml and image in the same location as the script
    script_dir = os.path.dirname(os.path.abspath(__file__))
    temp_dir = os.path.join(script_dir, 'temp')
    os.makedirs(temp_dir, exist_ok=True)

    temp_yaml_path = os.path.join(temp_dir, 'scaled_map.yaml')
    temp_img_path = os.path.join(temp_dir, 'scaled_map' + map_img_ext)

    # Write the scaled map yaml to the temporary file
    with open(temp_yaml_path, 'w') as file:
        yaml.dump(map_yaml, file)

    # Copy the map image to the temporary directory
    map_image_path = image_path
    with open(temp_img_path, 'wb') as file:
        with open(map_image_path, 'rb') as img_file:
            file.write(img_file.read())

    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        parameters=[{'yaml_filename': temp_yaml_path},
                    {'topic': 'map'},
                    {'frame_id': 'map'},
                    {'output': 'screen'},
                    {'use_sim_time': use_sim_time}],
    )
    nav_lifecycle_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time},
                    {'autostart': True},
                    {'node_names': ['map_server']}]
    )


    ego_xacro = None
    if bridge_params['vehicle_params'] == 'f1tenth':
        ego_xacro = "ego_racecar.xacro"
    elif bridge_params['vehicle_params'] == 'fullscale':
        ego_xacro = "ego_racecar_fullscale.xacro"
    elif bridge_params['vehicle_params'] == 'f1fifth':
        ego_xacro = "ego_racecar_f1fifth.xacro"
    else:
        raise ValueError('vehicle_params should be either f1tenth, fullscale, or f1fifth.')
    
    ego_robot_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='ego_robot_state_publisher',
        parameters=[
            {'robot_description': Command([
                'xacro ',
                os.path.join(gym_share, 'urdf', ego_xacro)
            ])},
            {'use_sim_time': use_sim_time},
        ],
        remappings=[('/robot_description', '/ego_robot_description')]
    )
    opp_robot_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='opp_robot_state_publisher',
        parameters=[
            {'robot_description': Command([
                'xacro ',
                os.path.join(gym_share, 'urdf', 'opp_racecar.xacro')
            ])},
            {'use_sim_time': use_sim_time},
        ],
        remappings=[('/robot_description', '/opp_robot_description')]
    )

    # finalize
    ld.add_action(
        DeclareLaunchArgument(
            'foxglove_host',
            default_value='localhost',
            description='Host for foxglove_bridge websocket server.',
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            'foxglove_port',
            default_value='8765',
            description='Port for foxglove_bridge websocket server.',
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            'foxglove_app_url',
            default_value='https://app.foxglove.dev',
            description='Foxglove app URL to open in a browser.',
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            'foxglove_layout',
            default_value=os.path.join(package_share, 'config', sim_profile, 'foxglove', 'f1tenth_monitor.json'),
            description='Path to Foxglove layout JSON.',
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            'open_foxglove',
            default_value=open_foxglove_default,
            description='Whether to open Foxglove automatically.',
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            'foxglove_target',
            default_value=foxglove_target_default,
            description="Where to open Foxglove: 'browser' or 'studio'.",
        )
    )
    ld.add_action(
        SetLaunchConfiguration(
            'foxglove_open_url',
            [foxglove_app_url, '/?ds=foxglove-websocket&ds.url=ws://', foxglove_host, ':', foxglove_port],
        )
    )
    ld.add_action(
        SetLaunchConfiguration(
            'foxglove_open_url',
            ['foxglove://open?ds=foxglove-websocket&ds.url=ws://', foxglove_host, ':', foxglove_port],
            condition=LaunchConfigurationEquals('foxglove_target', 'studio'),
        )
    )
    launch_map_server_str = LaunchConfiguration('launch_map_server').perform(context)
    launch_map_server = launch_map_server_str.lower() in ('true', '1')

    ld.add_action(bridge_node)
    if launch_map_server:
        ld.add_action(map_server_node)
        ld.add_action(nav_lifecycle_node)
    ld.add_action(ego_robot_publisher)
    ld.add_action(foxglove_bridge_node)
    if has_opp:
        opp_speed_scale_str = LaunchConfiguration('opp_speed_scale').perform(context).strip()
        opp_traj_type_str = LaunchConfiguration('opp_traj_type').perform(context).strip()
        opp_avoid_str = LaunchConfiguration('opp_avoid_obstacles').perform(context).strip().lower()
        opp_cfg = dict(config_dict.get('opp_driver', {}).get('ros__parameters', {}))
        if opp_speed_scale_str:
            opp_cfg['speed_scale'] = float(opp_speed_scale_str)
        if opp_traj_type_str:
            opp_cfg['traj_type'] = opp_traj_type_str
        if opp_avoid_str:
            opp_cfg['opp_avoid_obstacles'] = opp_avoid_str in ('true', '1')
        opp_params = [opp_cfg] if opp_cfg else [config]
        ld.add_action(opp_robot_publisher)
        ld.add_action(
            Node(
                package='f1tenth_gym_ros',
                executable='opp_driver',
                name='opp_driver',
                parameters=opp_params,
                output='screen',
            )
        )

    return ld.entities

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'sim_profile',
            default_value='SIM',
            description='Simulation profile config folder (e.g. SIM)'
        ),
        DeclareLaunchArgument(
            'map_yaml_path',
            default_value='',
            description='Path to map yaml file'
        ),
        DeclareLaunchArgument(
            'map_name',
            default_value='',
            description='Name or path of target map (e.g. ifac_roboracer)'
        ),
        DeclareLaunchArgument(
            'launch_map_server',
            default_value='true',
            description='Whether to launch map_server and lifecycle_manager in gym_bridge_launch'
        ),
        DeclareLaunchArgument(
            'num_agent',
            default_value='',
            description='Override number of simulated agents (1 or 2)'
        ),
        DeclareLaunchArgument(
            'opp_speed_scale',
            default_value='',
            description='Optional override for opp_driver speed_scale (defaults to SIM/sim.yaml)'
        ),
        DeclareLaunchArgument(
            'opp_traj_type',
            default_value='',
            description='Optional override for opp_driver traj_type (defaults to SIM/sim.yaml)'
        ),
        DeclareLaunchArgument(
            'ego_start_s',
            default_value='',
            description='Optional Frenet s [m] to spawn ego car for targeted sector testing'
        ),
        DeclareLaunchArgument(
            'opp_start_s',
            default_value='',
            description='Optional Frenet s [m] to spawn opponent car for targeted sector testing'
        ),
        DeclareLaunchArgument(
            'oracle',
            default_value='false',
            description='Independent oracle mode: publish Gym ground-truth obstacles to /perception/fake_obstacles'
        ),
        DeclareLaunchArgument(
            'realistic',
            default_value='false',
            description='Enable ORIN1-calibrated realistic Sim2Real profile (delay, slew, LiDAR noise/dropout, AMCL jitter, friction)'
        ),
        DeclareLaunchArgument(
            'sim_preset',
            default_value='medium',
            description='Named Sim2Real digital-twin preset when realistic:=true: slippery | medium | grippy (case-insensitive)'
        ),
        DeclareLaunchArgument(
            'sim_seed',
            default_value='',
            description='Optional RNG seed override for deterministic or domain-randomized simulation'
        ),
        DeclareLaunchArgument(
            'sim_mu',
            default_value='',
            description='Optional tire friction coefficient override (overrides preset mu; default medium=0.72 when realistic:=true)'
        ),
        DeclareLaunchArgument(
            'sim_wall_shift_m',
            default_value='0.0',
            description='Opt-in kicked-wall stress mode: inward wall shift [m] in Gym occupancy map only (0.0 = disabled)'
        ),
        DeclareLaunchArgument(
            'sim_wall_shift_s',
            default_value='-1.0',
            description='Target Frenet s [m] center for kicked-wall shift (-1.0 = auto-pick highest |kappa| corner)'
        ),
        DeclareLaunchArgument(
            'sim_wall_shift_len_m',
            default_value='3.0',
            description='Arc length [m] of kicked-wall shifted sector'
        ),
        DeclareLaunchArgument(
            'sim_wall_shift_side',
            default_value='outer',
            description='Which wall to shift inward: outer | left | right'
        ),
        DeclareLaunchArgument(
            'opp_avoid_obstacles',
            default_value='true',
            description='Enable reactive /opp_scan obstacle avoidance in opp_driver'
        ),
        OpaqueFunction(function=launch_setup)
    ])
