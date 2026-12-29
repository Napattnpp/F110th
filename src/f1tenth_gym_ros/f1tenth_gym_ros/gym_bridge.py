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

import collections
import math
import pathlib
import sys
import time

# Ensure repo-local f1tenth_gym (with virtual_obstacles & OBB ray-casting) takes precedence over system pip
for _parent in pathlib.Path(__file__).resolve().parents:
    _local_gym = _parent / "src" / "f1tenth_gym_ros" / "f1tenth_gym"
    if (_local_gym / "f1tenth_gym").is_dir():
        if str(_local_gym) not in sys.path:
            sys.path.insert(0, str(_local_gym))
        break
    _sibling_gym = _parent / "f1tenth_gym"
    if (_sibling_gym / "f1tenth_gym").is_dir():
        if str(_sibling_gym) not in sys.path:
            sys.path.insert(0, str(_sibling_gym))
        break

import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool, String

from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import PoseWithCovarianceStamped
from geometry_msgs.msg import Twist
from geometry_msgs.msg import TransformStamped
from geometry_msgs.msg import Transform
from geometry_msgs.msg import Quaternion
from ackermann_msgs.msg import AckermannDriveStamped
from f110_msgs.msg import Obstacle, ObstacleArray, WpntArray
from tf2_ros import TransformBroadcaster
from ament_index_python.packages import get_package_share_directory

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation

from f1tenth_gym.envs import F110Env
from f1tenth_gym.envs.env_config import (
    EnvConfig,
    ControlConfig,
    SimulationConfig,
    ObservationConfig,
    ResetConfig,
    LoopCounterMode,
)
from f1tenth_gym.envs.action import LongitudinalActionType, SteerActionType
from f1tenth_gym.envs.dynamic_models import (
    DynamicModel,
    get_f1tenth_vehicle_parameters,
    get_fullscale_vehicle_parameters,
    get_f1fifth_vehicle_parameters,
)
from f1tenth_gym.envs.integrators import IntegratorType
from f1tenth_gym.envs.lidar import LiDARConfig
from f1tenth_gym.envs.observation import ObservationType
from f1tenth_gym.envs.reset import ResetStrategy
from f1tenth_gym.envs.track import Track, Raceline

SIM_REALISTIC_PRESETS = {
    'slippery': {
        'mu': 0.55,
        'drive_delay_ms': 55.0,
        'steer_slew_rate': 2.5,
        'lidar_noise_std': 0.020,
        'lidar_dropout_prob': 0.03,
        'odom_pos_noise_std': 0.030,
        'odom_yaw_noise_std': 0.018,
    },
    'medium': {
        'mu': 0.72,
        'drive_delay_ms': 40.0,
        'steer_slew_rate': 2.8,
        'lidar_noise_std': 0.015,
        'lidar_dropout_prob': 0.02,
        'odom_pos_noise_std': 0.025,
        'odom_yaw_noise_std': 0.015,
    },
    'grippy': {
        'mu': 0.90,
        'drive_delay_ms': 30.0,
        'steer_slew_rate': 3.1,
        'lidar_noise_std': 0.012,
        'lidar_dropout_prob': 0.01,
        'odom_pos_noise_std': 0.018,
        'odom_yaw_noise_std': 0.012,
    },
}


def _resolve_sim_preset(preset_name: str) -> tuple[str, dict]:
    key = str(preset_name).strip().lower() or 'medium'
    if key not in SIM_REALISTIC_PRESETS:
        valid = ', '.join(SIM_REALISTIC_PRESETS.keys())
        raise ValueError(f"Unknown sim_preset '{preset_name}'. Expected one of: {valid}")
    return key, SIM_REALISTIC_PRESETS[key]


def _resolve_yaml_path(base_path: pathlib.Path) -> pathlib.Path:
    if base_path.suffix in (".yaml", ".yml"):
        return base_path
    candidates = (
        base_path.with_suffix(".yaml"),
        base_path.with_suffix(".yml"),
        base_path.parent / f"{base_path.stem}_map.yaml",
    )
    for candidate in candidates:
        if candidate.exists():
            return candidate
    return base_path.with_suffix(".yaml")


def _resolve_map_yaml_path(map_path: str) -> pathlib.Path | None:
    path = pathlib.Path(map_path)
    if not path.is_absolute():
        if path.exists() or _resolve_yaml_path(path).exists():
            path = path.resolve()
        else:
            share_dir = pathlib.Path(get_package_share_directory("f1tenth_gym_ros"))
            path = share_dir / map_path

    # Check candidates: direct yaml, clean/ subfolder (ADR-004), or raw yaml
    candidates = (
        path,
        path / "clean" / f"{path.name}.yaml",
        path / f"{path.name}.yaml",
    )
    for cand in candidates:
        yaml_cand = _resolve_yaml_path(cand)
        if yaml_cand.exists():
            return yaml_cand.resolve()

    return None


def _load_track_from_yaml(map_yaml_path: pathlib.Path, scale: float) -> tuple[Track, bool]:
    track_spec = Track.load_spec(track=map_yaml_path.stem, filespec=str(map_yaml_path))
    track_spec.resolution = track_spec.resolution * scale
    track_spec.origin = (
        track_spec.origin[0] * scale,
        track_spec.origin[1] * scale,
        track_spec.origin[2],
    )

    image_path = map_yaml_path.parent / track_spec.image
    flip_op = getattr(Image, "Transpose", Image).FLIP_TOP_BOTTOM
    image = Image.open(image_path).transpose(flip_op)
    occupancy_map = np.array(image).astype(np.float32)
    occupancy_map[occupancy_map <= 128] = 0.0
    occupancy_map[occupancy_map > 128] = 255.0

    centerline_candidates = [
        map_yaml_path.parent / f"{map_yaml_path.stem}_centerline.csv",
        map_yaml_path.parent.parent / "waypoints" / f"{map_yaml_path.stem}_centerline.csv",
        map_yaml_path.parent.parent / "centerline" / f"{map_yaml_path.stem}_centerline.csv",
        map_yaml_path.parent.parent / "centerline" / "centerline.csv",
    ]
    raceline_candidates = [
        map_yaml_path.parent / f"{map_yaml_path.stem}_raceline.csv",
        map_yaml_path.parent.parent / "waypoints" / f"{map_yaml_path.stem}_raceline.csv",
        map_yaml_path.parent.parent / "raceline" / f"{map_yaml_path.stem}_raceline.csv",
        map_yaml_path.parent.parent / "raceline" / "raceline.csv",
    ]
    centerline = None
    raceline = None
    for cand in centerline_candidates:
        if cand.exists():
            centerline = Raceline.from_centerline_file(cand, track_scale=scale)
            break
    for cand in raceline_candidates:
        if cand.exists():
            raceline = Raceline.from_raceline_file(cand, track_scale=scale)
            break

    if raceline is None:
        raceline = centerline
    if centerline is None:
        centerline = raceline

    track = Track(
        spec=track_spec,
        filepath=str(map_yaml_path.absolute()),
        ext=image_path.suffix,
        occupancy_map=occupancy_map,
        centerline=centerline,
        raceline=raceline,
    )
    has_reference_line = centerline is not None or raceline is not None
    return track, has_reference_line


def _apply_kicked_wall_shift(
    track: Track,
    shift_m: float,
    shift_s: float = -1.0,
    shift_len_m: float = 3.0,
    shift_side: str = "outer",
) -> dict | None:
    """Shift a corner wall inward in Gym's occupancy_map only (leaving map_server untouched).

    Returns metadata dict ``{side, shift_m, s0, s1, s_center, track_length, pixels}``
    when applied, or ``None`` if ``shift_m <= 0.0`` or no reference line is available.
    """
    shift_m = float(shift_m)
    if shift_m <= 0.0:
        return None

    ref_line = track.centerline if track.centerline is not None else track.raceline
    if ref_line is None or ref_line.xs is None or len(ref_line.xs) < 3:
        return None

    xs = np.asarray(ref_line.xs, dtype=np.float64)
    ys = np.asarray(ref_line.ys, dtype=np.float64)

    # Drop duplicate closing endpoint if present so periodic interpolation is strictly increasing
    if len(xs) > 3 and math.hypot(xs[-1] - xs[0], ys[-1] - ys[0]) < 1e-4:
        xs = xs[:-1]
        ys = ys[:-1]
        raw_yaws = (
            np.asarray(ref_line.yaws[:-1], dtype=np.float64)
            if ref_line.yaws is not None and len(ref_line.yaws) == len(ref_line.xs)
            else None
        )
        raw_ks = (
            np.asarray(ref_line.ks[:-1], dtype=np.float64)
            if ref_line.ks is not None and len(ref_line.ks) == len(ref_line.xs)
            else None
        )
    else:
        raw_yaws = (
            np.asarray(ref_line.yaws, dtype=np.float64)
            if ref_line.yaws is not None and len(ref_line.yaws) == len(xs)
            else None
        )
        raw_ks = (
            np.asarray(ref_line.ks, dtype=np.float64)
            if ref_line.ks is not None and len(ref_line.ks) == len(xs)
            else None
        )

    dx_fwd = np.roll(xs, -1) - xs
    dy_fwd = np.roll(ys, -1) - ys
    seg_ds = np.hypot(dx_fwd, dy_fwd)
    track_length = float(np.sum(seg_ds))
    if track_length <= 1e-3:
        return None
    ss = np.concatenate([[0.0], np.cumsum(seg_ds[:-1])])

    if raw_yaws is not None and np.all(np.isfinite(raw_yaws)):
        psis = raw_yaws
    else:
        dx_c = np.roll(xs, -1) - np.roll(xs, 1)
        dy_c = np.roll(ys, -1) - np.roll(ys, 1)
        psis = np.arctan2(dy_c, dx_c)

    if raw_ks is not None and np.all(np.isfinite(raw_ks)):
        kappas = raw_ks
    else:
        dpsi = np.arctan2(
            np.sin(np.roll(psis, -1) - np.roll(psis, 1)),
            np.cos(np.roll(psis, -1) - np.roll(psis, 1)),
        )
        ds_c = np.maximum(np.roll(seg_ds, 1) + seg_ds, 1e-4)
        kappas = dpsi / ds_c

    if float(shift_s) < 0.0:
        abs_k = np.abs(kappas)
        if float(np.max(abs_k)) > 1e-3:
            mean_ds = max(track_length / len(xs), 1e-3)
            win = max(1, int(round(1.0 / mean_ds)))
            if win > 1:
                pad = win // 2
                padded = np.concatenate([abs_k[-pad:], abs_k, abs_k[:pad]])
                kernel = np.ones(2 * pad + 1, dtype=np.float64) / (2 * pad + 1)
                smooth_k = np.convolve(padded, kernel, mode="valid")[: len(abs_k)]
                apex_idx = int(np.argmax(smooth_k))
            else:
                apex_idx = int(np.argmax(abs_k))
            s_center = float(ss[apex_idx])
        else:
            s_center = 0.35 * track_length
    else:
        s_center = float(shift_s) % track_length

    eff_len = min(max(0.1, float(shift_len_m)), track_length)
    s0 = (s_center - 0.5 * eff_len) % track_length
    s1 = (s_center + 0.5 * eff_len) % track_length

    signed_dist = (ss - s_center + 0.5 * track_length) % track_length - 0.5 * track_length
    sector_mask = np.abs(signed_dist) <= 0.5 * eff_len
    if not np.any(sector_mask):
        sector_mask[int(np.argmin(np.abs(signed_dist)))] = True

    side_req = str(shift_side).strip().lower() or "outer"
    if side_req == "left":
        resolved_side = "left"
    elif side_req == "right":
        resolved_side = "right"
    elif side_req == "outer":
        mean_kappa = float(np.mean(kappas[sector_mask]))
        resolved_side = "right" if mean_kappa > 0.0 else "left"
    else:
        raise ValueError(
            f"Unknown sim_wall_shift_side '{shift_side}'. Expected 'outer', 'left', or 'right'."
        )

    occ = track.occupancy_map
    orig_occ = occ.copy()
    height, width = occ.shape[:2]
    res = float(track.spec.resolution)
    orig_x, orig_y, orig_theta = (
        float(track.spec.origin[0]),
        float(track.spec.origin[1]),
        float(track.spec.origin[2]),
    )
    orig_c = math.cos(orig_theta)
    orig_s = math.sin(orig_theta)

    def _world_to_rc(wx: float, wy: float) -> tuple[int, int]:
        xt = wx - orig_x
        yt = wy - orig_y
        xr = xt * orig_c + yt * orig_s
        yr = -xt * orig_s + yt * orig_c
        if xr < 0.0 or xr >= width * res or yr < 0.0 or yr >= height * res:
            return -1, -1
        return int(yr / res), int(xr / res)

    # Periodic arrays for smooth interpolation over [0, track_length]
    s_ext = np.concatenate([ss, [track_length]])
    x_ext = np.concatenate([xs, [xs[0]]])
    y_ext = np.concatenate([ys, [ys[0]]])
    cos_ext = np.concatenate([np.cos(psis), [math.cos(psis[0])]])
    sin_ext = np.concatenate([np.sin(psis), [math.sin(psis[0])]])

    ds_sample = min(0.4 * res, 0.025)
    n_samples = max(2, int(math.ceil(eff_len / ds_sample)) + 1)
    offsets = np.linspace(-0.5 * eff_len, 0.5 * eff_len, n_samples)
    s_queries = (s_center + offsets) % track_length

    qx = np.interp(s_queries, s_ext, x_ext)
    qy = np.interp(s_queries, s_ext, y_ext)
    qpsi = np.arctan2(
        np.interp(s_queries, s_ext, sin_ext),
        np.interp(s_queries, s_ext, cos_ext),
    )

    march_step = 0.4 * res
    max_search = 6.0
    n_march = int(math.ceil(max_search / march_step))
    min_thick = max(shift_m, 2.5 * res)

    for wx, wy, psi in zip(qx, qy, qpsi):
        if resolved_side == "left":
            nx, ny = -math.sin(psi), math.cos(psi)
        else:
            nx, ny = math.sin(psi), -math.cos(psi)
        tx, ty = math.cos(psi), math.sin(psi)

        # Ray-march outward against original occupancy_map to find the existing wall face
        d_wall = None
        for step_i in range(1, n_march + 1):
            d = step_i * march_step
            r, c = _world_to_rc(wx + d * nx, wy + d * ny)
            if r < 0 or c < 0 or orig_occ[r, c] <= 0.0:
                d_wall = d
                break
        if d_wall is None:
            continue

        # Paint a solid, leak-free wall slab extending inward by shift_m (min 2-3 px thick)
        d_in_start = max(0.0, d_wall - shift_m)
        d_in_end = max(d_wall + 0.5 * res, d_in_start + min_thick)
        n_fill = max(2, int(math.ceil((d_in_end - d_in_start) / march_step)) + 1)
        for d_fill in np.linspace(d_in_start, d_in_end, n_fill):
            bx = wx + d_fill * nx
            by = wy + d_fill * ny
            # Small tangent footprint ensures zero diagonal pinholes on curved walls
            for t_off in (-0.4 * res, 0.0, 0.4 * res):
                r, c = _world_to_rc(bx + t_off * tx, by + t_off * ty)
                if 0 <= r < height and 0 <= c < width:
                    occ[r, c] = 0.0

    pixels_changed = int(np.sum((orig_occ > 0.0) & (occ == 0.0)))
    return {
        "side": resolved_side,
        "shift_m": shift_m,
        "s0": s0,
        "s1": s1,
        "s_center": s_center,
        "track_length": track_length,
        "pixels": pixels_changed,
    }

class GymBridge(Node):
    def __init__(self):
        super().__init__('gym_bridge')

        self.declare_parameter('ego_namespace', 'ego_racecar')
        self.declare_parameter('ego_odom_topic', 'odom')
        self.declare_parameter('ego_opp_odom_topic', 'opp_odom')
        self.declare_parameter('ego_scan_topic', 'scan')
        self.declare_parameter('ego_drive_topic', 'drive')
        self.declare_parameter('opp_namespace', 'opp_racecar')
        self.declare_parameter('opp_odom_topic', 'odom')
        self.declare_parameter('opp_ego_odom_topic', 'opp_odom')
        self.declare_parameter('opp_scan_topic', 'opp_scan')
        self.declare_parameter('opp_drive_topic', 'opp_drive')
        self.declare_parameter('lidar_enabled', True)
        self.declare_parameter('lidar_base_link_to_lidar_tf', [0.275, 0.0, 0.0])
        self.declare_parameter('lidar_noise_std', -1.0)
        self.declare_parameter('lidar_dropout_prob', -1.0)
        self.declare_parameter('scan_num_beams', 1080)
        self.declare_parameter('scan_range_min', 0.0)
        self.declare_parameter('scan_range_max', 30.0)
        self.declare_parameter('scan_angle_min', -135.0)
        self.declare_parameter('scan_angle_max', 135.0)
        self.declare_parameter('map_path', 'ifac_roboracer')
        self.declare_parameter('sim_map_name', '')
        self.declare_parameter('oracle_mode', False)
        self.declare_parameter('realistic_sim', False)
        self.declare_parameter('sim_preset', 'medium')
        self.declare_parameter('sim_seed', 12345)
        self.declare_parameter('sim_mu', -1.0)
        self.declare_parameter('drive_delay_ms', -1.0)
        self.declare_parameter('steer_slew_rate', -1.0)
        self.declare_parameter('odom_pos_noise_std', -1.0)
        self.declare_parameter('odom_yaw_noise_std', -1.0)
        self.declare_parameter('odom_noise_tau_s', 0.25)
        self.declare_parameter('sim_wall_shift_m', 0.0)
        self.declare_parameter('sim_wall_shift_s', -1.0)
        self.declare_parameter('sim_wall_shift_len_m', 3.0)
        self.declare_parameter('sim_wall_shift_side', 'outer')
        self.declare_parameter('map_img_ext', '.png')
        self.declare_parameter('num_agent', 1)
        self.declare_parameter('sx', 0.0)
        self.declare_parameter('sy', 0.0)
        self.declare_parameter('stheta', 0.0)
        self.declare_parameter('sx1', 2.0)
        self.declare_parameter('sy1', 0.5)
        self.declare_parameter('stheta1', 0.0)
        self.declare_parameter('kb_teleop', True)
        self.declare_parameter('scale', 1.0)
        self.declare_parameter('vehicle_params', 'f1tenth')
        self.declare_parameter('async_mode', True)
        # Flag to know whether to publish the sim time or not
        # Has to be different than use_sim_time so we can still use real time to trigger timer callbacks
        self.declare_parameter('use_sim_time_bridge', False)

        # check num_agents
        num_agents = self.get_parameter('num_agent').value
        if num_agents < 1 or num_agents > 2:
            raise ValueError('num_agents should be either 1 or 2.')
        elif type(num_agents) != int:
            raise ValueError('num_agents should be an int.')

        self.vehicle_params = None
        vehicle_params_key = self.get_parameter('vehicle_params').value
        if vehicle_params_key == 'f1tenth':
            self.vehicle_params = get_f1tenth_vehicle_parameters()
        elif vehicle_params_key == 'fullscale':
            self.vehicle_params = get_fullscale_vehicle_parameters()
        elif vehicle_params_key == 'f1fifth':
            self.vehicle_params = get_f1fifth_vehicle_parameters()
        else:
            raise ValueError('vehicle_params should be either f1tenth, fullscale, or f1fifth.')

        self.realistic_sim = bool(self.get_parameter('realistic_sim').value)
        sim_seed = int(self.get_parameter('sim_seed').value)
        self.sim_seed = sim_seed
        self.realistic_rng = np.random.default_rng(sim_seed + 1000)

        if self.realistic_sim:
            self.sim_preset, preset_cfg = _resolve_sim_preset(
                self.get_parameter('sim_preset').value
            )
        else:
            self.sim_preset = 'ideal'
            preset_cfg = None

        sim_mu_param = float(self.get_parameter('sim_mu').value)
        if sim_mu_param > 0.0:
            effective_mu = sim_mu_param
        elif preset_cfg is not None:
            effective_mu = float(preset_cfg['mu'])
        else:
            effective_mu = float(self.vehicle_params.mu)
        if not math.isclose(effective_mu, float(self.vehicle_params.mu), rel_tol=1e-9, abs_tol=1e-9):
            self.vehicle_params = self.vehicle_params.with_updates(mu=effective_mu)

        drive_delay_param = float(self.get_parameter('drive_delay_ms').value)
        self.drive_delay_ms = (
            drive_delay_param
            if drive_delay_param >= 0.0
            else (float(preset_cfg['drive_delay_ms']) if preset_cfg is not None else 0.0)
        )
        steer_slew_param = float(self.get_parameter('steer_slew_rate').value)
        self.steer_slew_rate = (
            steer_slew_param
            if steer_slew_param >= 0.0
            else (float(preset_cfg['steer_slew_rate']) if preset_cfg is not None else 0.0)
        )
        lidar_dropout_param = float(self.get_parameter('lidar_dropout_prob').value)
        self.lidar_dropout_prob = float(
            np.clip(
                lidar_dropout_param
                if lidar_dropout_param >= 0.0
                else (float(preset_cfg['lidar_dropout_prob']) if preset_cfg is not None else 0.0),
                0.0,
                1.0,
            )
        )
        odom_pos_param = float(self.get_parameter('odom_pos_noise_std').value)
        self.odom_pos_noise_std = (
            odom_pos_param
            if odom_pos_param >= 0.0
            else (float(preset_cfg['odom_pos_noise_std']) if preset_cfg is not None else 0.0)
        )
        odom_yaw_param = float(self.get_parameter('odom_yaw_noise_std').value)
        self.odom_yaw_noise_std = (
            odom_yaw_param
            if odom_yaw_param >= 0.0
            else (float(preset_cfg['odom_yaw_noise_std']) if preset_cfg is not None else 0.0)
        )
        self.odom_noise_tau_s = max(1e-3, float(self.get_parameter('odom_noise_tau_s').value))

        scale = self.get_parameter('scale').value
        self.map_scale = float(scale)
        self.sim_map_name = self.get_parameter('sim_map_name').value
        self.virtual_actor_stale_timeout_sec = 0.5  # Ten missed 20 Hz Studio updates.
        self.virtual_actors = {}
        self.virtual_actor_last_update = None
        map_path = self.get_parameter('map_path').value
        map_yaml_path = _resolve_map_yaml_path(map_path)

        if map_yaml_path is not None:
            self.get_logger().info('Loading map from path: %s' % map_yaml_path)
            try:
                loaded_map = Track.from_track_path(map_yaml_path, track_scale=scale)
                has_reference_line = (
                    loaded_map.centerline is not None or loaded_map.raceline is not None
                )
            except (ValueError, FileNotFoundError) as ex:
                if isinstance(ex, FileNotFoundError) or "centerline" in str(ex) or "raceline" in str(ex):
                    loaded_map, has_reference_line = _load_track_from_yaml(map_yaml_path, scale)
                else:
                    raise
        else:
            self.get_logger().info('Loading map by name: %s' % map_path)
            loaded_map = Track.from_track_name(map_path, track_scale=scale)
            has_reference_line = loaded_map.centerline is not None or loaded_map.raceline is not None

        if not has_reference_line:
            self.get_logger().warning(
                'Map has no centerline/raceline; disabling frenet frame and lap counting.'
            )

        sim_wall_shift_m = float(self.get_parameter('sim_wall_shift_m').value)
        if sim_wall_shift_m > 0.0:
            sim_wall_shift_s = float(self.get_parameter('sim_wall_shift_s').value)
            sim_wall_shift_len_m = float(self.get_parameter('sim_wall_shift_len_m').value)
            sim_wall_shift_side = str(self.get_parameter('sim_wall_shift_side').value)
            shift_info = _apply_kicked_wall_shift(
                loaded_map,
                shift_m=sim_wall_shift_m,
                shift_s=sim_wall_shift_s,
                shift_len_m=sim_wall_shift_len_m,
                shift_side=sim_wall_shift_side,
            )
            if shift_info is not None:
                self.get_logger().info(
                    f"[KICKED-WALL SIM] Shifted {shift_info['side']} wall inward by "
                    f"{shift_info['shift_m']:.2f}m over s=[{shift_info['s0']:.2f}..{shift_info['s1']:.2f}]m "
                    f"({shift_info['pixels']} pixels)"
                )
            else:
                self.get_logger().warning(
                    "[KICKED-WALL SIM] Requested wall shift skipped: map has no reference line."
                )
            
        lidar_enabled = self.get_parameter('lidar_enabled').value
        scan_num_beams = self.get_parameter('scan_num_beams').value
        if not isinstance(scan_num_beams, int):
            if isinstance(scan_num_beams, float) and scan_num_beams.is_integer():
                scan_num_beams = int(scan_num_beams)
            else:
                raise ValueError('scan_num_beams must be an integer.')
        lidar_noise_param = float(self.get_parameter('lidar_noise_std').value)
        lidar_noise_std = (
            lidar_noise_param
            if lidar_noise_param >= 0.0
            else (float(preset_cfg['lidar_noise_std']) if preset_cfg is not None else 0.01)
        )
        lidar_base_link_to_lidar_tf = self.get_parameter(
            'lidar_base_link_to_lidar_tf'
        ).value
        if len(lidar_base_link_to_lidar_tf) != 3:
            raise ValueError('lidar_base_link_to_lidar_tf must be [x, y, yaw].')
        lidar_base_link_to_lidar_tf = tuple(lidar_base_link_to_lidar_tf)
        scan_range_min = self.get_parameter('scan_range_min').value
        scan_range_max = self.get_parameter('scan_range_max').value
        scan_angle_min = self.get_parameter('scan_angle_min').value
        scan_angle_max = self.get_parameter('scan_angle_max').value
        lidar_cfg = LiDARConfig(
            enabled=lidar_enabled,
            num_beams=scan_num_beams,
            range_min=scan_range_min,
            range_max=scan_range_max,
            angle_min=np.deg2rad(scan_angle_min),
            angle_max=np.deg2rad(scan_angle_max),
            noise_std=lidar_noise_std,
            base_link_to_lidar_tf=lidar_base_link_to_lidar_tf,
        )
        self.lidar_cfg = lidar_cfg

        loop_counter = (
            LoopCounterMode.FRENET_BASED if has_reference_line else LoopCounterMode.TOGGLE
        )
        compute_frenet = has_reference_line
        self.sim_dt = 0.01
        self.drive_delay_steps = max(
            0, int(round(self.drive_delay_ms / (self.sim_dt * 1000.0)))
        )
        self.ego_cmd_queue = collections.deque([(0.0, 0.0)] * self.drive_delay_steps)
        self.ego_applied_steer = 0.0
        self._odom_noise_state = np.zeros(3, dtype=np.float64)

        simulation_cfg = SimulationConfig(
            timestep=self.sim_dt,
            integrator_timestep=self.sim_dt,
            integrator=IntegratorType.RK4,
            dynamics_model=DynamicModel.ST,
            loop_counter=loop_counter,
            compute_frenet_frame=compute_frenet,
        )
        self.declare_parameter('enable_steer_delay', False)  # Set False for ideal sim by default; set True to enable physical delay
        self.declare_parameter('steer_delay_steps', 6)  # 6 steps * 0.01s = 60ms physical steering latency when enabled

        enable_steer_delay = self.get_parameter('enable_steer_delay').value
        steer_delay_steps = self.get_parameter('steer_delay_steps').value if enable_steer_delay else 0

        control_cfg = ControlConfig(
            longitudinal_mode=LongitudinalActionType.SPEED,
            steering_mode=SteerActionType.STEERING_ANGLE,
            steer_delay_steps=steer_delay_steps,
        )
        observation_cfg = ObservationConfig(type=ObservationType.DIRECT)
        reset_cfg = ResetConfig(strategy=ResetStrategy.MAP_RANDOM_STATIC)

        env_config = EnvConfig(
            seed=sim_seed,
            map_name=loaded_map,
            map_scale=scale,
            params=self.vehicle_params,
            num_agents=num_agents,
            control_config=control_cfg,
            simulation_config=simulation_cfg,
            observation_config=observation_cfg,
            reset_config=reset_cfg,
            lidar_config=lidar_cfg,
            render_enabled=False,
        )
        self.env = F110Env(config=env_config, render_mode=None)

        if self.realistic_sim or sim_mu_param > 0.0 or self.drive_delay_ms > 0.0 or self.lidar_dropout_prob > 0.0:
            self.get_logger().info(
                f"Sim2Real profile active: realistic={self.realistic_sim}, preset={self.sim_preset}, "
                f"seed={sim_seed}, mu={self.vehicle_params.mu:.3f}, "
                f"drive_delay_ms={self.drive_delay_ms:.1f} ({self.drive_delay_steps} steps), "
                f"steer_slew_rate={self.steer_slew_rate:.2f} rad/s, "
                f"lidar_noise_std={lidar_noise_std:.4f} m, lidar_dropout_prob={self.lidar_dropout_prob:.3f}, "
                f"odom_noise=({self.odom_pos_noise_std:.3f} m, {self.odom_yaw_noise_std:.3f} rad)"
            )

        sx = self.get_parameter('sx').value
        sy = self.get_parameter('sy').value
        stheta = self.get_parameter('stheta').value
        self.ego_pose = [sx, sy, stheta]
        self.ego_pub_pose = [sx, sy, stheta]
        self.ego_speed = [0.0, 0.0, 0.0]
        self.ego_requested_speed = 0.0
        self.ego_steer = 0.0
        self.ego_collision = False
        self.ego_collision_source = "none"
        self.oracle_mode = bool(self.get_parameter('oracle_mode').value)
        self.oracle_wpnts_xy = None
        self.oracle_wpnts_s = None
        self.oracle_wpnts_psi = None
        self.oracle_track_len = 0.0
        ego_scan_topic = self.get_parameter('ego_scan_topic').value
        ego_drive_topic = self.get_parameter('ego_drive_topic').value
        self.angle_min = self.lidar_cfg.angle_min
        self.angle_max = self.lidar_cfg.angle_max
        self.angle_inc = self.lidar_cfg.angle_increment
        self.scan_range_min = self.lidar_cfg.range_min
        self.scan_range_max = self.lidar_cfg.range_max
        self.ego_namespace = self.get_parameter('ego_namespace').value
        ego_odom_topic = self.ego_namespace + '/' + self.get_parameter('ego_odom_topic').value
        self.scan_tf = self.lidar_cfg.base_link_to_lidar_tf
        
        if num_agents == 2:
            self.has_opp = True
            self.opp_namespace = self.get_parameter('opp_namespace').value
            sx1 = self.get_parameter('sx1').value
            sy1 = self.get_parameter('sy1').value
            stheta1 = self.get_parameter('stheta1').value
            self.opp_pose = [sx1, sy1, stheta1]
            self.opp_speed = [0.0, 0.0, 0.0]
            self.opp_requested_speed = 0.0
            self.opp_steer = 0.0
            self.opp_collision = False
            self.env.reset(options={"poses": np.array([[sx, sy, stheta], [sx1, sy1, stheta1]])})
            self._update_sim_state()

            opp_scan_topic = self.get_parameter('opp_scan_topic').value
            opp_odom_topic = self.opp_namespace + '/' + self.get_parameter('opp_odom_topic').value
            opp_drive_topic = self.get_parameter('opp_drive_topic').value

            ego_opp_odom_topic = self.ego_namespace + '/' + self.get_parameter('ego_opp_odom_topic').value
            opp_ego_odom_topic = self.opp_namespace + '/' + self.get_parameter('opp_ego_odom_topic').value
        else:
            self.has_opp = False
            self.env.reset(options={"poses": np.array([[sx, sy, stheta]])})
            self._update_sim_state()

        if not self.get_parameter('async_mode').value:
            self.get_logger().info('Running in synchronous mode. Simulation will step only on new /drive messages.')
            # topic publishing timer slowly, fallback for if the controller is waiting for a first odom and scan
            self.timer = self.create_timer(1, self.timer_callback)
        else:
            self.get_logger().info('Running in asynchronous mode. Simulation will step using a timer callback.')
            # sim physical step timer
            self.drive_timer = self.create_timer(0.01, self.drive_timer_callback)
            # topic publishing timer
            self.timer = self.create_timer(0.004, self.timer_callback)

        # transform broadcaster
        self.br = TransformBroadcaster(self)

        # publishers
        self.ego_scan_pub = self.create_publisher(LaserScan, ego_scan_topic, 10)
        self.ego_odom_pub = self.create_publisher(Odometry, ego_odom_topic, 10)
        self.ego_gt_odom_pub = self.create_publisher(Odometry, '/sim/ego_gt_odom', 10)
        self.ego_collision_pub = self.create_publisher(Bool, '/sim/ego_collision', 10)
        self.ego_collision_source_pub = self.create_publisher(String, '/sim/collision_source', 10)
        self.oracle_pub = None
        if self.oracle_mode:
            self.oracle_pub = self.create_publisher(ObstacleArray, '/perception/fake_obstacles', 10)
            self.create_subscription(WpntArray, '/global_waypoints', self._oracle_wpnts_cb, 10)
        self.ego_drive_published = False
        if num_agents == 2:
            self.opp_scan_pub = self.create_publisher(LaserScan, opp_scan_topic, 10)
            self.ego_opp_odom_pub = self.create_publisher(Odometry, ego_opp_odom_topic, 10)
            self.opp_odom_pub = self.create_publisher(Odometry, opp_odom_topic, 10)
            self.opp_ego_odom_pub = self.create_publisher(Odometry, opp_ego_odom_topic, 10)
            self.opp_drive_published = False
            
        if self.get_parameter('use_sim_time_bridge').value:
            self.get_logger().info('Using simulation time. Will publish /clock topic. Drive and odom will be as fast as possible.')
            self.clock_pub = self.create_publisher(Clock, '/clock', 10)
            if self.get_parameter('async_mode').value:
                # Set drive timer to 0 to trigger the callback asap
                self.drive_timer.timer_period_ns = 0
                self.timer.timer_period_ns = 0

        # subscribers
        self.ego_drive_sub = self.create_subscription(
            AckermannDriveStamped,
            ego_drive_topic,
            self.drive_callback,
            10)
        self.ego_teleop_sub = self.create_subscription(
            AckermannDriveStamped,
            'teleop',
            self.drive_callback,
            10)
        self.ego_reset_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/initialpose',
            self.ego_reset_callback,
            10)
        if num_agents == 2:
            self.opp_drive_sub = self.create_subscription(
                AckermannDriveStamped,
                opp_drive_topic,
                self.opp_drive_callback,
                10)
            self.opp_reset_sub = self.create_subscription(
                PoseStamped,
                '/goal_pose',
                self.opp_reset_callback,
                10)

        if self.get_parameter('kb_teleop').value:
            self.teleop_sub = self.create_subscription(
                Twist,
                '/cmd_vel',
                self.teleop_callback,
                10)

        self.sim_paused = False            
        self.pause_subscriber = self.create_subscription(
            Bool,
            '/pause_sim',
            self.pause_callback,
            10)
        self.virtual_actors_sub = self.create_subscription(
            MarkerArray, '/sim/actors', self.virtual_actors_callback, 10
        )

    def virtual_actors_callback(self, msg: MarkerArray):
        """Store Web Studio actor geometry for Gym's scan and collision step."""
        self.virtual_actor_last_update = time.monotonic()
        for marker in msg.markers:
            prefix, separator, actor_map = marker.ns.partition(':')
            if prefix != 'sim_studio_obstacles' or not separator or actor_map != self.sim_map_name:
                continue
            key = (marker.ns, marker.id)
            if marker.action == Marker.DELETEALL:
                self.virtual_actors.clear()
            elif marker.action == Marker.DELETE:
                self.virtual_actors.pop(key, None)
            elif marker.action == Marker.ADD:
                if marker.header.frame_id.lstrip('/') != 'map':
                    self.get_logger().warning(
                        f"Ignoring simulator actor {key}: expected map frame, got '{marker.header.frame_id}'",
                        throttle_duration_sec=2.0,
                    )
                    continue
                if marker.scale.x <= 0.0 or marker.scale.y <= 0.0:
                    continue
                yaw = Rotation.from_quat([
                    marker.pose.orientation.x,
                    marker.pose.orientation.y,
                    marker.pose.orientation.z,
                    marker.pose.orientation.w,
                ]).as_euler('xyz')[2]
                self.virtual_actors[key] = (
                    marker.pose.position.x * self.map_scale,
                    marker.pose.position.y * self.map_scale,
                    yaw,
                    marker.scale.x * self.map_scale,
                    marker.scale.y * self.map_scale,
                )
        self._apply_virtual_actors()

    def _apply_virtual_actors(self):
        if not self.virtual_actors:
            self.env.unwrapped.sim.set_virtual_obstacles(np.empty((0, 5), dtype=np.float64))
            return
        keys = list(self.virtual_actors.keys())
        poses = np.asarray([self.virtual_actors[k] for k in keys], dtype=np.float64)
        actor_ids = [str(k[1]) for k in keys]
        self.env.unwrapped.sim.set_virtual_obstacles(poses, actor_ids=actor_ids)

    def _refresh_virtual_actors(self):
        if (
            self.virtual_actor_last_update is not None
            and time.monotonic() - self.virtual_actor_last_update > self.virtual_actor_stale_timeout_sec
        ):
            self.virtual_actors.clear()
            self.virtual_actor_last_update = None
            self._apply_virtual_actors()

    def pause_callback(self, msg):
        self.sim_paused = msg.data
        self.get_logger().info(f"Simulation {'paused' if self.sim_paused else 'resumed'}")

    def drive_callback(self, drive_msg):
        if self.sim_paused:
            return  # Skip stepping the sim if paused

        self.ego_requested_speed = drive_msg.drive.speed
        self.ego_steer = np.clip(drive_msg.drive.steering_angle, self.vehicle_params.s_min, self.vehicle_params.s_max)
        
        if not self.get_parameter('async_mode').value:
            # step the sim immediately and publish odom and scan
            self.drive_timer_callback()
            self.timer_callback()

    def opp_drive_callback(self, drive_msg):
        if self.sim_paused:
            return  # Skip stepping the sim if paused

        self.opp_requested_speed = drive_msg.drive.speed
        self.opp_steer = np.clip(drive_msg.drive.steering_angle, self.vehicle_params.s_min, self.vehicle_params.s_max)
        
        if not self.get_parameter('async_mode').value:
            # step the sim immediately and publish odom and scan
            self.drive_timer_callback()
            self.timer_callback()

    def ego_reset_callback(self, pose_msg):
        if self.sim_paused:
            return  # Skip stepping the sim if paused

        rx = pose_msg.pose.pose.position.x
        ry = pose_msg.pose.pose.position.y
        rqx = pose_msg.pose.pose.orientation.x
        rqy = pose_msg.pose.pose.orientation.y
        rqz = pose_msg.pose.pose.orientation.z
        rqw = pose_msg.pose.pose.orientation.w
        rtheta = Rotation.from_quat([rqx, rqy, rqz, rqw]).as_euler('xyz')[2]
        self._reset_realistic_state()
        if self.has_opp:
            opp_pose = [self.opp_pose[0], self.opp_pose[1], self.opp_pose[2]]
            self.env.reset(options={"poses": np.array([[rx, ry, rtheta], opp_pose])})
        else:
            self.env.reset(options={"poses": np.array([[rx, ry, rtheta]])})
        self._update_sim_state()

    def _reset_realistic_state(self):
        self.ego_requested_speed = 0.0
        self.ego_steer = 0.0
        self.ego_applied_steer = 0.0
        self.ego_cmd_queue = collections.deque([(0.0, 0.0)] * self.drive_delay_steps)
        self._odom_noise_state[:] = 0.0

    def _step_ego_actuator(self):
        cmd_steer = float(self.ego_steer)
        cmd_speed = float(self.ego_requested_speed)
        if self.drive_delay_steps > 0:
            self.ego_cmd_queue.append((cmd_steer, cmd_speed))
            delayed_steer, delayed_speed = self.ego_cmd_queue.popleft()
        else:
            delayed_steer, delayed_speed = cmd_steer, cmd_speed

        if self.steer_slew_rate > 0.0:
            max_delta = self.steer_slew_rate * self.sim_dt
            delta = float(np.clip(delayed_steer - self.ego_applied_steer, -max_delta, max_delta))
            applied_steer = float(
                np.clip(
                    self.ego_applied_steer + delta,
                    self.vehicle_params.s_min,
                    self.vehicle_params.s_max,
                )
            )
        else:
            applied_steer = delayed_steer

        self.ego_applied_steer = applied_steer
        return applied_steer, delayed_speed

    def opp_reset_callback(self, pose_msg):
        if self.sim_paused:
            return  # Skip stepping the sim if paused

        if self.has_opp:
            rx = pose_msg.pose.position.x
            ry = pose_msg.pose.position.y
            rqx = pose_msg.pose.orientation.x
            rqy = pose_msg.pose.orientation.y
            rqz = pose_msg.pose.orientation.z
            rqw = pose_msg.pose.orientation.w
            rtheta = Rotation.from_quat([rqx, rqy, rqz, rqw]).as_euler('xyz')[2]
            self.env.reset(options={"poses": np.array([self.ego_pose, [rx, ry, rtheta]])})
            self._update_sim_state()

    def teleop_callback(self, twist_msg):
        if self.sim_paused:
            return  # Skip stepping the sim if paused

        self.ego_requested_speed = twist_msg.linear.x

        if abs(twist_msg.angular.z) > 0.0:
            self.ego_steer = np.clip(twist_msg.angular.z, self.vehicle_params.s_min, self.vehicle_params.s_max)
        else:
            self.ego_steer = 0.0

        if not self.get_parameter('async_mode').value:
            self.drive_timer_callback()
            self.timer_callback()

    def drive_timer_callback(self):
        self._refresh_virtual_actors()
        if self.sim_paused:
            return  # Skip stepping the sim if paused

        ego_steer_cmd, ego_speed_cmd = self._step_ego_actuator()
        if not self.has_opp:
            _, _, self.done, _, _ = self.env.step(
                np.array([[ego_steer_cmd, ego_speed_cmd]])
            )
        else:
            _, _, self.done, _, _ = self.env.step(
                np.array(
                    [
                        [ego_steer_cmd, ego_speed_cmd],
                        [self.opp_steer, self.opp_requested_speed],
                    ]
                )
            )
        self._update_sim_state()
        if self.get_parameter('use_sim_time_bridge').value:
            clock_msg = Clock()
            sim_time = self.env.unwrapped.sim_time
            clock_msg.clock.sec = int(sim_time // 1.0)
            clock_msg.clock.nanosec = int((sim_time % 1.0) * 1e9)
            self.clock_pub.publish(clock_msg)

    def timer_callback(self):
        if self.sim_paused:
            return  # Skip stepping the sim if paused
        
        ts = self.get_clock().now().to_msg()
        if self.get_parameter('use_sim_time_bridge').value:
            # Ensure sim-time stamps the messages   
            sim_time = self.env.unwrapped.sim_time
            ts.sec = int(sim_time // 1.0)
            ts.nanosec = int((sim_time % 1.0) * 1e9)

        # pub scans
        scan = LaserScan()
        scan.header.stamp = ts
        scan.header.frame_id = self.ego_namespace + '/laser'
        scan.angle_min = self.angle_min
        scan.angle_max = self.angle_max
        scan.angle_increment = self.angle_inc
        scan.range_min = self.scan_range_min
        scan.range_max = self.scan_range_max
        # convert each element to float from numpy.float32
        self.ego_scan = [float(x) for x in self.ego_scan]
        scan.ranges = self.ego_scan
        self.ego_scan_pub.publish(scan)

        if self.has_opp:
            opp_scan = LaserScan()
            opp_scan.header.stamp = ts
            opp_scan.header.frame_id = self.opp_namespace + '/laser'
            opp_scan.angle_min = self.angle_min
            opp_scan.angle_max = self.angle_max
            opp_scan.angle_increment = self.angle_inc
            opp_scan.range_min = self.scan_range_min
            opp_scan.range_max = self.scan_range_max
            self.opp_scan = [float(x) for x in self.opp_scan]
            opp_scan.ranges = self.opp_scan
            self.opp_scan_pub.publish(opp_scan)

        # pub tf and collision state
        self.ego_collision_pub.publish(Bool(data=bool(self.ego_collision)))
        self.ego_collision_source_pub.publish(String(data=str(self.ego_collision_source)))
        if self.oracle_mode and self.oracle_pub is not None:
            self._publish_oracle_obstacles(ts)
        self._publish_odom(ts)
        self._publish_transforms(ts)
        self._publish_laser_transforms(ts)
        self._publish_wheel_transforms(ts)

    def _oracle_wpnts_cb(self, msg: WpntArray):
        if self.oracle_wpnts_xy is not None or not msg.wpnts:
            return
        self.oracle_wpnts_xy = np.asarray([(w.x_m, w.y_m) for w in msg.wpnts], dtype=np.float64)
        self.oracle_wpnts_s = np.asarray([w.s_m for w in msg.wpnts], dtype=np.float64)
        self.oracle_wpnts_psi = np.asarray([w.psi_rad for w in msg.wpnts], dtype=np.float64)
        self.oracle_track_len = float(self.oracle_wpnts_s[-1] + 0.1) if len(self.oracle_wpnts_s) > 0 else 1000.0

    def _project_frenet(self, x: float, y: float):
        d2 = (self.oracle_wpnts_xy[:, 0] - x) ** 2 + (self.oracle_wpnts_xy[:, 1] - y) ** 2
        idx = int(np.argmin(d2))
        wx, wy = self.oracle_wpnts_xy[idx]
        psi = float(self.oracle_wpnts_psi[idx])
        s = float(self.oracle_wpnts_s[idx])
        dx, dy = x - wx, y - wy
        d = float(-dx * np.sin(psi) + dy * np.cos(psi))
        s = float((s + dx * np.cos(psi) + dy * np.sin(psi)) % self.oracle_track_len)
        return s, d, psi

    def _publish_oracle_obstacles(self, ts):
        if self.oracle_wpnts_xy is None:
            return
        msg = ObstacleArray()
        msg.header.stamp = ts
        msg.header.frame_id = 'frenet'

        # 1. Static/scenario virtual actors (independent of num_agent)
        for idx, actor in enumerate(self.env.unwrapped.sim.virtual_obstacles):
            s, d, _ = self._project_frenet(float(actor[0]), float(actor[1]))
            size = float(max(actor[3], actor[4]))
            obs = Obstacle()
            obs.id = idx + 100
            obs.s_center = s
            obs.d_center = d
            obs.s_start = (s - size / 2.0) % self.oracle_track_len
            obs.s_end = (s + size / 2.0) % self.oracle_track_len
            obs.d_left = d + size / 2.0
            obs.d_right = d - size / 2.0
            obs.size = size
            obs.vs = 0.0
            obs.vd = 0.0
            obs.is_static = True
            obs.is_visible = True
            obs.is_actually_a_gap = False
            msg.obstacles.append(obs)

        # 2. Native opponent vehicle if num_agent == 2
        if self.has_opp:
            s, d, psi = self._project_frenet(self.opp_pose[0], self.opp_pose[1])
            opp_yaw = self.opp_pose[2]
            # opp_speed[0], opp_speed[1] are in opp body frame
            vx_w = self.opp_speed[0] * np.cos(opp_yaw) - self.opp_speed[1] * np.sin(opp_yaw)
            vy_w = self.opp_speed[0] * np.sin(opp_yaw) + self.opp_speed[1] * np.cos(opp_yaw)
            vs = float(vx_w * np.cos(psi) + vy_w * np.sin(psi))
            vd = float(-vx_w * np.sin(psi) + vy_w * np.cos(psi))
            size = float(self.vehicle_params.length)
            half_w = float(self.vehicle_params.width) / 2.0
            obs = Obstacle()
            obs.id = 1
            obs.s_center = s
            obs.d_center = d
            obs.s_start = (s - size / 2.0) % self.oracle_track_len
            obs.s_end = (s + size / 2.0) % self.oracle_track_len
            obs.d_left = d + half_w
            obs.d_right = d - half_w
            obs.size = size
            obs.vs = vs
            obs.vd = vd
            obs.is_static = False
            obs.is_visible = True
            obs.is_actually_a_gap = False
            msg.obstacles.append(obs)

        self.oracle_pub.publish(msg)

    def _update_sim_state(self):
        sim_state = self.env.unwrapped.sim.state
        scans = sim_state.scans
        poses = sim_state.poses
        std_state = sim_state.standard_state

        ego_scan = np.asarray(scans[0], dtype=np.float64)
        if self.lidar_dropout_prob > 0.0:
            drop_mask = self.realistic_rng.random(ego_scan.shape[0]) < self.lidar_dropout_prob
            if np.any(drop_mask):
                ego_scan = ego_scan.copy()
                ego_scan[drop_mask] = float('inf')
        self.ego_scan = ego_scan.tolist()

        self.ego_pose[0] = float(poses[0, 0])
        self.ego_pose[1] = float(poses[0, 1])
        self.ego_pose[2] = float(poses[0, 2])
        if self.odom_pos_noise_std > 0.0 or self.odom_yaw_noise_std > 0.0:
            alpha = math.exp(-self.sim_dt / self.odom_noise_tau_s)
            corr_scale = math.sqrt(0.85 * max(0.0, 1.0 - alpha * alpha))
            white_scale = math.sqrt(0.15)
            sigmas = np.array(
                [self.odom_pos_noise_std, self.odom_pos_noise_std, self.odom_yaw_noise_std],
                dtype=np.float64,
            )
            self._odom_noise_state = (
                alpha * self._odom_noise_state
                + corr_scale * sigmas * self.realistic_rng.standard_normal(3)
            )
            total_noise = (
                self._odom_noise_state
                + white_scale * sigmas * self.realistic_rng.standard_normal(3)
            )
            max_bound = 3.5 * sigmas
            total_noise = np.clip(total_noise, -max_bound, max_bound)
            self.ego_pub_pose = [
                self.ego_pose[0] + float(total_noise[0]),
                self.ego_pose[1] + float(total_noise[1]),
                self.ego_pose[2] + float(total_noise[2]),
            ]
        else:
            self.ego_pub_pose = [self.ego_pose[0], self.ego_pose[1], self.ego_pose[2]]
        ego_speed = float(std_state[0, 3])
        ego_beta = float(std_state[0, 6])
        self.ego_speed[0] = float(ego_speed * np.cos(ego_beta))
        self.ego_speed[1] = float(ego_speed * np.sin(ego_beta))
        self.ego_speed[2] = float(std_state[0, 5])
        self.ego_collision = bool(sim_state.collisions[0] > 0.5)
        sources = getattr(self.env.unwrapped.sim, 'collision_sources', None)
        self.ego_collision_source = str(sources[0]) if sources else ("unknown" if self.ego_collision else "none")

        if self.has_opp:
            self.opp_scan = list(scans[1])
            self.opp_pose[0] = float(poses[1, 0])
            self.opp_pose[1] = float(poses[1, 1])
            self.opp_pose[2] = float(poses[1, 2])
            opp_speed = float(std_state[1, 3])
            opp_beta = float(std_state[1, 6])
            self.opp_speed[0] = float(opp_speed * np.cos(opp_beta))
            self.opp_speed[1] = float(opp_speed * np.sin(opp_beta))
            self.opp_speed[2] = float(std_state[1, 5])

        

    def _publish_odom(self, ts):
        ego_odom = Odometry()
        ego_odom.header.stamp = ts
        ego_odom.header.frame_id = 'map'
        ego_odom.child_frame_id = self.ego_namespace + '/base_link'
        ego_odom.pose.pose.position.x = self.ego_pub_pose[0]
        ego_odom.pose.pose.position.y = self.ego_pub_pose[1]
        ego_quat = Rotation.from_euler('xyz', [0., 0., self.ego_pub_pose[2]]).as_quat()
        ego_odom.pose.pose.orientation.x = ego_quat[0]
        ego_odom.pose.pose.orientation.y = ego_quat[1]
        ego_odom.pose.pose.orientation.z = ego_quat[2]
        ego_odom.pose.pose.orientation.w = ego_quat[3]
        ego_odom.twist.twist.linear.x = self.ego_speed[0]
        ego_odom.twist.twist.linear.y = self.ego_speed[1]
        ego_odom.twist.twist.angular.z = self.ego_speed[2]
        self.ego_odom_pub.publish(ego_odom)

        ego_gt_odom = Odometry()
        ego_gt_odom.header.stamp = ts
        ego_gt_odom.header.frame_id = 'map'
        ego_gt_odom.child_frame_id = self.ego_namespace + '/base_link'
        ego_gt_odom.pose.pose.position.x = self.ego_pose[0]
        ego_gt_odom.pose.pose.position.y = self.ego_pose[1]
        ego_gt_quat = Rotation.from_euler('xyz', [0., 0., self.ego_pose[2]]).as_quat()
        ego_gt_odom.pose.pose.orientation.x = ego_gt_quat[0]
        ego_gt_odom.pose.pose.orientation.y = ego_gt_quat[1]
        ego_gt_odom.pose.pose.orientation.z = ego_gt_quat[2]
        ego_gt_odom.pose.pose.orientation.w = ego_gt_quat[3]
        ego_gt_odom.twist.twist.linear.x = self.ego_speed[0]
        ego_gt_odom.twist.twist.linear.y = self.ego_speed[1]
        ego_gt_odom.twist.twist.angular.z = self.ego_speed[2]
        self.ego_gt_odom_pub.publish(ego_gt_odom)

        if self.has_opp:
            opp_odom = Odometry()
            opp_odom.header.stamp = ts
            opp_odom.header.frame_id = 'map'
            opp_odom.child_frame_id = self.opp_namespace + '/base_link'
            opp_odom.pose.pose.position.x = self.opp_pose[0]
            opp_odom.pose.pose.position.y = self.opp_pose[1]
            opp_quat = Rotation.from_euler('xyz', [0., 0., self.opp_pose[2]]).as_quat()
            opp_odom.pose.pose.orientation.x = opp_quat[0]
            opp_odom.pose.pose.orientation.y = opp_quat[1]
            opp_odom.pose.pose.orientation.z = opp_quat[2]
            opp_odom.pose.pose.orientation.w = opp_quat[3]
            opp_odom.twist.twist.linear.x = self.opp_speed[0]
            opp_odom.twist.twist.linear.y = self.opp_speed[1]
            opp_odom.twist.twist.angular.z = self.opp_speed[2]
            self.opp_odom_pub.publish(opp_odom)
            self.opp_ego_odom_pub.publish(ego_odom)
            self.ego_opp_odom_pub.publish(opp_odom)

    def _publish_transforms(self, ts):
        ego_t = Transform()
        ego_t.translation.x = self.ego_pub_pose[0]
        ego_t.translation.y = self.ego_pub_pose[1]
        ego_t.translation.z = 0.0
        ego_quat = Rotation.from_euler('xyz', [0.0, 0.0, self.ego_pub_pose[2]]).as_quat()
        ego_t.rotation.x = ego_quat[0]
        ego_t.rotation.y = ego_quat[1]
        ego_t.rotation.z = ego_quat[2]
        ego_t.rotation.w = ego_quat[3]

        ego_ts = TransformStamped()
        ego_ts.transform = ego_t
        ego_ts.header.stamp = ts
        ego_ts.header.frame_id = 'map'
        ego_ts.child_frame_id = self.ego_namespace + '/base_link'
        self.br.sendTransform(ego_ts)

        if self.has_opp:
            opp_t = Transform()
            opp_t.translation.x = self.opp_pose[0]
            opp_t.translation.y = self.opp_pose[1]
            opp_t.translation.z = 0.0
            opp_quat = Rotation.from_euler('xyz', [0.0, 0.0, self.opp_pose[2]]).as_quat()
            opp_t.rotation.x = opp_quat[0]
            opp_t.rotation.y = opp_quat[1]
            opp_t.rotation.z = opp_quat[2]
            opp_t.rotation.w = opp_quat[3]

            opp_ts = TransformStamped()
            opp_ts.transform = opp_t
            opp_ts.header.stamp = ts
            opp_ts.header.frame_id = 'map'
            opp_ts.child_frame_id = self.opp_namespace + '/base_link'
            self.br.sendTransform(opp_ts)

    def _publish_wheel_transforms(self, ts):
        ego_wheel_ts = TransformStamped()
        ego_wheel_quat = Rotation.from_euler('xyz', [0., 0., self.ego_applied_steer]).as_quat()
        ego_wheel_ts.transform.rotation.x = ego_wheel_quat[0]
        ego_wheel_ts.transform.rotation.y = ego_wheel_quat[1]
        ego_wheel_ts.transform.rotation.z = ego_wheel_quat[2]
        ego_wheel_ts.transform.rotation.w = ego_wheel_quat[3]
        ego_wheel_ts.header.stamp = ts
        ego_wheel_ts.header.frame_id = self.ego_namespace + '/front_left_hinge'
        ego_wheel_ts.child_frame_id = self.ego_namespace + '/front_left_wheel'
        self.br.sendTransform(ego_wheel_ts)
        ego_wheel_ts.header.frame_id = self.ego_namespace + '/front_right_hinge'
        ego_wheel_ts.child_frame_id = self.ego_namespace + '/front_right_wheel'
        self.br.sendTransform(ego_wheel_ts)

        if self.has_opp:
            opp_wheel_ts = TransformStamped()
            opp_wheel_quat = Rotation.from_euler('xyz', [0., 0., self.opp_steer]).as_quat()
            opp_wheel_ts.transform.rotation.x = opp_wheel_quat[0]
            opp_wheel_ts.transform.rotation.y = opp_wheel_quat[1]
            opp_wheel_ts.transform.rotation.z = opp_wheel_quat[2]
            opp_wheel_ts.transform.rotation.w = opp_wheel_quat[3]
            opp_wheel_ts.header.stamp = ts
            opp_wheel_ts.header.frame_id = self.opp_namespace + '/front_left_hinge'
            opp_wheel_ts.child_frame_id = self.opp_namespace + '/front_left_wheel'
            self.br.sendTransform(opp_wheel_ts)
            opp_wheel_ts.header.frame_id = self.opp_namespace + '/front_right_hinge'
            opp_wheel_ts.child_frame_id = self.opp_namespace + '/front_right_wheel'
            self.br.sendTransform(opp_wheel_ts)

    def _publish_laser_transforms(self, ts):
        scan_quat = Rotation.from_euler('xyz', [0.0, 0.0, self.scan_tf[2]]).as_quat()
        ego_scan_ts = TransformStamped()
        ego_scan_ts.transform.translation.x = self.scan_tf[0]
        ego_scan_ts.transform.translation.y = self.scan_tf[1]
        ego_scan_ts.transform.translation.z = 0.0
        ego_scan_ts.transform.rotation.x = scan_quat[0]
        ego_scan_ts.transform.rotation.y = scan_quat[1]
        ego_scan_ts.transform.rotation.z = scan_quat[2]
        ego_scan_ts.transform.rotation.w = scan_quat[3]
        ego_scan_ts.header.stamp = ts
        ego_scan_ts.header.frame_id = self.ego_namespace + '/base_link'
        ego_scan_ts.child_frame_id = self.ego_namespace + '/laser'
        self.br.sendTransform(ego_scan_ts)

        if self.has_opp:
            opp_scan_ts = TransformStamped()
            opp_scan_ts.transform.translation.x = self.scan_tf[0]
            opp_scan_ts.transform.translation.y = self.scan_tf[1]
            opp_scan_ts.transform.translation.z = 0.0
            opp_scan_ts.transform.rotation.x = scan_quat[0]
            opp_scan_ts.transform.rotation.y = scan_quat[1]
            opp_scan_ts.transform.rotation.z = scan_quat[2]
            opp_scan_ts.transform.rotation.w = scan_quat[3]
            opp_scan_ts.header.stamp = ts
            opp_scan_ts.header.frame_id = self.opp_namespace + '/base_link'
            opp_scan_ts.child_frame_id = self.opp_namespace + '/laser'
            self.br.sendTransform(opp_scan_ts)

def main(args=None):
    rclpy.init(args=args)
    gym_bridge = GymBridge()
    rclpy.spin(gym_bridge)

if __name__ == '__main__':
    main()
