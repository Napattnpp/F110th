#!/usr/bin/env python3
"""
Adapter node bridging AutoDRIVE RoboRacer ROS 2 topics to the F110th stack.

AutoDRIVE -> F110th:
  /autodrive/roboracer_1/lidar          -> /scan (LaserScan, frame_id='laser')
  /autodrive/roboracer_1/imu            -> /imu/data_raw & /vesc/sensors/imu/raw (frame_id='imu_link')
  /autodrive/roboracer_1/{encoders,ips} -> /odom (odom -> base_link) & /ego_racecar/odom (map -> base_link when GT)
  /autodrive/roboracer_1/collision_count -> /sim/ego_collision (Bool) & /sim/collision_source (String)
  static TFs: base_link -> laser, base_link -> imu_link, and map -> odom (when GT + publish_map_tf)

F110th -> AutoDRIVE:
  /drive (AckermannDriveStamped) -> /autodrive/roboracer_1/throttle_command (Float32, [-1, 1])
                                 -> /autodrive/roboracer_1/steering_command (Float32, [-1, 1])
"""

import math
from typing import List, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)

from ackermann_msgs.msg import AckermannDriveStamped
from f110_msgs.msg import WpntArray
from geometry_msgs.msg import Point, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import Bool, Float32, Int32, String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
import json
from collections import deque
import numpy as np


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def _yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def _raycast_obb_into_ranges(
    ranges: np.ndarray,
    beam_cos: np.ndarray,
    beam_sin: np.ndarray,
    lx: float,
    ly: float,
    lyaw: float,
    cx: float,
    cy: float,
    cyaw: float,
    half_l: float,
    half_w: float,
    r_min: float,
    r_max: float,
) -> float:
    """Intersect 2D LiDAR rays with an oriented bounding box (OBB) in map frame.

    Mutates ``ranges`` in-place with ``min(ranges, hit_t)`` for valid hits while
    preserving REP-117 ``+inf`` on unobstructed beams. Returns the minimum
    Euclidean distance from the laser origin to the OBB boundary (0.0 if inside).
    """
    # Transform laser origin into OBB local frame
    dx = lx - cx
    dy = ly - cy
    c_o = math.cos(cyaw)
    s_o = math.sin(cyaw)
    ox = dx * c_o + dy * s_o
    oy = -dx * s_o + dy * c_o

    # Closest point distance from laser origin to OBB (for fast culling & collision)
    clamped_x = max(-half_l, min(half_l, ox))
    clamped_y = max(-half_w, min(half_w, oy))
    dist_to_obb = math.hypot(ox - clamped_x, oy - clamped_y)
    if dist_to_obb > r_max:
        return dist_to_obb

    # Rotate unit ray directions from laser frame -> map frame -> OBB local frame
    d_yaw = lyaw - cyaw
    c_d = math.cos(d_yaw)
    s_d = math.sin(d_yaw)
    rx = beam_cos * c_d - beam_sin * s_d
    ry = beam_cos * s_d + beam_sin * c_d

    # Vectorized slab intersection against [-half_l, half_l] x [-half_w, half_w]
    eps = 1e-9
    with np.errstate(divide='ignore', invalid='ignore'):
        inv_rx = np.where(np.abs(rx) > eps, 1.0 / rx, np.inf)
        inv_ry = np.where(np.abs(ry) > eps, 1.0 / ry, np.inf)

        tx1 = (-half_l - ox) * inv_rx
        tx2 = (half_l - ox) * inv_rx
        tmin_x = np.minimum(tx1, tx2)
        tmax_x = np.maximum(tx1, tx2)
        parallel_x = np.abs(rx) <= eps
        if abs(ox) > half_l:
            tmin_x = np.where(parallel_x, np.inf, tmin_x)
            tmax_x = np.where(parallel_x, -np.inf, tmax_x)
        else:
            tmin_x = np.where(parallel_x, -np.inf, tmin_x)
            tmax_x = np.where(parallel_x, np.inf, tmax_x)

        ty1 = (-half_w - oy) * inv_ry
        ty2 = (half_w - oy) * inv_ry
        tmin_y = np.minimum(ty1, ty2)
        tmax_y = np.maximum(ty1, ty2)
        parallel_y = np.abs(ry) <= eps
        if abs(oy) > half_w:
            tmin_y = np.where(parallel_y, np.inf, tmin_y)
            tmax_y = np.where(parallel_y, -np.inf, tmax_y)
        else:
            tmin_y = np.where(parallel_y, -np.inf, tmin_y)
            tmax_y = np.where(parallel_y, np.inf, tmax_y)

    t_enter = np.maximum(tmin_x, tmin_y)
    t_exit = np.minimum(tmax_x, tmax_y)
    hit_mask = (t_exit >= np.maximum(t_enter, 0.0)) & (t_enter >= r_min) & (t_enter <= r_max)
    if np.any(hit_mask):
        cur = ranges[hit_mask]
        cand = t_enter[hit_mask]
        # Replace only if closer (handles +inf naturally since cand < +inf is True)
        better = np.isnan(cur) | (cand < cur)
        if np.any(better):
            idx = np.flatnonzero(hit_mask)[better]
            ranges[idx] = cand[better]
    return dist_to_obb


class AutoDriveF110thAdapter(Node):
    def __init__(self) -> None:
        super().__init__('autodrive_f110th_adapter')

        # Vehicle & control parameters
        self.declare_parameter('max_steer_rad', 0.5236)
        self.declare_parameter('steering_sign', 1.0)
        # Empirically calibrated from AutoDRIVE Unity IPS vs encoder displacement (0.059 overshot by +22.5%)
        self.declare_parameter('wheel_radius', 0.048)
        self.declare_parameter('k_ff', 0.025)
        self.declare_parameter('k_p', 0.045)
        self.declare_parameter('k_i', 0.012)
        self.declare_parameter('k_brake', 0.32)
        self.declare_parameter('max_phys_accel', 4.5)
        self.declare_parameter('max_phys_decel', 6.5)
        self.declare_parameter('max_throttle', 0.25)
        self.declare_parameter('min_throttle', -0.60)
        self.declare_parameter('cmd_timeout_s', 0.5)
        self.declare_parameter('control_rate_hz', 50.0)
        self.declare_parameter('use_sim_speed', False)
        self.declare_parameter('use_ground_truth_odom', False)
        self.declare_parameter('auto_init_amcl', False)
        self.declare_parameter('auto_init_amcl_delay_s', 1.5)
        self.declare_parameter('virtual_obstacles_json', '')
        self.declare_parameter('ghost_opponent_enable', False)
        self.declare_parameter('ghost_opponent_speed_scale', 0.45)
        self.declare_parameter('ghost_opponent_start_s', 8.0)
        self.declare_parameter('ghost_opponent_length', 0.55)
        self.declare_parameter('ghost_opponent_width', 0.30)
        # Adversarial Sim2Real fault-injection parameters (all 0/False by default)
        self.declare_parameter('stress_enable', False)
        self.declare_parameter('stress_delay_ms', 35.0)
        self.declare_parameter('stress_lidar_dropout', 0.05)
        self.declare_parameter('stress_lidar_noise_std', 0.03)
        self.declare_parameter('stress_enc_scale_bias', 0.08)
        self.declare_parameter('stress_gyro_bias', 0.02)
        self.declare_parameter('stress_seed', 42)
        self.declare_parameter('publish_static_tf', True)
        self.declare_parameter('publish_odom_tf', True)
        self.declare_parameter('publish_map_tf', True)
        self.declare_parameter('base_frame_id', 'base_link')
        self.declare_parameter('odom_frame_id', 'odom')
        self.declare_parameter('map_frame_id', 'map')
        self.declare_parameter('scan_frame_id', 'laser')
        self.declare_parameter('imu_frame_id', 'imu_link')

        self.max_steer_rad = float(self.get_parameter('max_steer_rad').value)
        self.steering_sign = float(self.get_parameter('steering_sign').value)
        self.wheel_radius = float(self.get_parameter('wheel_radius').value)
        self.k_ff = float(self.get_parameter('k_ff').value)
        self.k_p = float(self.get_parameter('k_p').value)
        self.k_i = float(self.get_parameter('k_i').value)
        self.k_brake = float(self.get_parameter('k_brake').value)
        self.max_phys_accel = float(self.get_parameter('max_phys_accel').value)
        self.max_phys_decel = float(self.get_parameter('max_phys_decel').value)
        self.max_throttle = float(self.get_parameter('max_throttle').value)
        self.min_throttle = float(self.get_parameter('min_throttle').value)
        self.cmd_timeout_s = float(self.get_parameter('cmd_timeout_s').value)
        self.use_sim_speed = bool(self.get_parameter('use_sim_speed').value)
        self.use_ground_truth_odom = bool(self.get_parameter('use_ground_truth_odom').value)
        self.auto_init_amcl = bool(self.get_parameter('auto_init_amcl').value)
        self.auto_init_amcl_delay_s = float(self.get_parameter('auto_init_amcl_delay_s').value)
        self.ghost_opponent_enable = bool(self.get_parameter('ghost_opponent_enable').value)
        self.ghost_opponent_speed_scale = float(self.get_parameter('ghost_opponent_speed_scale').value)
        self.ghost_opponent_start_s = float(self.get_parameter('ghost_opponent_start_s').value)
        self.ghost_opponent_length = float(self.get_parameter('ghost_opponent_length').value)
        self.ghost_opponent_width = float(self.get_parameter('ghost_opponent_width').value)
        self.stress_enable = bool(self.get_parameter('stress_enable').value)
        self.stress_delay_s = max(0.0, float(self.get_parameter('stress_delay_ms').value) * 1e-3)
        self.stress_lidar_dropout = _clamp(float(self.get_parameter('stress_lidar_dropout').value), 0.0, 0.5)
        self.stress_lidar_noise_std = max(0.0, float(self.get_parameter('stress_lidar_noise_std').value))
        self.stress_enc_scale_bias = float(self.get_parameter('stress_enc_scale_bias').value)
        self.stress_gyro_bias = float(self.get_parameter('stress_gyro_bias').value)
        self._stress_rng = np.random.default_rng(int(self.get_parameter('stress_seed').value))
        self._cmd_delay_queue = deque()  # (release_time_sec, throttle, steering)
        self._last_delayed_cmd = (0.0, 0.0)
        self._virtual_obstacles = []
        raw_obs_json = str(self.get_parameter('virtual_obstacles_json').value or '').strip()
        if raw_obs_json:
            try:
                if raw_obs_json.startswith('['):
                    parsed = json.loads(raw_obs_json)
                    if isinstance(parsed, list):
                        for item in parsed:
                            self._virtual_obstacles.append((
                                float(item['x']),
                                float(item['y']),
                                float(item.get('yaw', 0.0)),
                                0.5 * float(item.get('length', 0.50)),
                                0.5 * float(item.get('width', 0.35)),
                            ))
                else:
                    # Semicolon-separated YAML-safe spec: "x,y[,yaw[,length[,width]]];..."
                    for token in raw_obs_json.split(';'):
                        parts = [p.strip() for p in token.split(',') if p.strip()]
                        if len(parts) >= 2:
                            ox = float(parts[0])
                            oy = float(parts[1])
                            oyaw = float(parts[2]) if len(parts) >= 3 else 0.0
                            ol = float(parts[3]) if len(parts) >= 4 else 0.50
                            ow = float(parts[4]) if len(parts) >= 5 else 0.35
                            self._virtual_obstacles.append((ox, oy, oyaw, 0.5 * ol, 0.5 * ow))
            except Exception as exc:
                self.get_logger().error(f'Failed to parse virtual_obstacles_json: {exc}')
        self.publish_static_tf = bool(self.get_parameter('publish_static_tf').value)
        self.publish_odom_tf = bool(self.get_parameter('publish_odom_tf').value)
        self.publish_map_tf = bool(self.get_parameter('publish_map_tf').value)
        self.base_frame_id = str(self.get_parameter('base_frame_id').value)
        self.odom_frame_id = str(self.get_parameter('odom_frame_id').value)
        self.map_frame_id = str(self.get_parameter('map_frame_id').value)
        self.scan_frame_id = str(self.get_parameter('scan_frame_id').value)
        self.imu_frame_id = str(self.get_parameter('imu_frame_id').value)

        # QoS matching autodrive_bridge (RELIABLE, VOLATILE, KEEP_LAST, depth=1)
        ad_qos = QoSProfile(
            durability=QoSDurabilityPolicy.VOLATILE,
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Subscribers from F110th stack
        self.create_subscription(AckermannDriveStamped, '/drive', self._on_drive, 10)
        if self.auto_init_amcl:
            self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl_pose, 10)
            self.create_subscription(Odometry, '/pf/pose/odom', self._on_pf_pose, 10)
        if self.ghost_opponent_enable:
            self.create_subscription(WpntArray, '/global_waypoints', self._on_global_wpnts, 10)

        # Subscribers from AutoDRIVE bridge (always subscribe to speed, ips, collision_count)
        self.create_subscription(LaserScan, '/autodrive/roboracer_1/lidar', self._on_lidar, ad_qos)
        self.create_subscription(Imu, '/autodrive/roboracer_1/imu', self._on_imu, ad_qos)
        self.create_subscription(JointState, '/autodrive/roboracer_1/left_encoder', self._on_left_enc, ad_qos)
        self.create_subscription(JointState, '/autodrive/roboracer_1/right_encoder', self._on_right_enc, ad_qos)
        self.create_subscription(Float32, '/autodrive/roboracer_1/speed', self._on_sim_speed, ad_qos)
        self.create_subscription(Point, '/autodrive/roboracer_1/ips', self._on_ips, ad_qos)
        self.create_subscription(Int32, '/autodrive/roboracer_1/collision_count', self._on_collision_count, ad_qos)

        # Publishers to AutoDRIVE bridge
        self.throttle_pub = self.create_publisher(Float32, '/autodrive/roboracer_1/throttle_command', ad_qos)
        self.steering_pub = self.create_publisher(Float32, '/autodrive/roboracer_1/steering_command', ad_qos)

        # Publishers to F110th stack
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.imu_raw_pub = self.create_publisher(Imu, '/imu/data_raw', 10)
        self.vesc_imu_pub = self.create_publisher(Imu, '/vesc/sensors/imu/raw', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.gt_odom_pub = self.create_publisher(Odometry, '/ego_racecar/odom', 10)
        self.collision_pub = self.create_publisher(Bool, '/sim/ego_collision', 10)
        self.collision_src_pub = self.create_publisher(String, '/sim/collision_source', 10)
        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

        # TF broadcasters
        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)
        self._publish_static_tfs()

        # Internal state
        self._target_speed: float = 0.0
        self._target_steer_rad: float = 0.0
        self._last_drive_time: Optional[float] = None
        self._speed_integral: float = 0.0
        self._last_ctrl_time: Optional[float] = None

        self._left_enc: Optional[float] = None
        self._right_enc: Optional[float] = None
        self._prev_avg_enc: Optional[float] = None
        self._prev_enc_time: Optional[float] = None
        self._enc_speed: float = 0.0
        self._enc_slip_active: bool = False
        self._sim_speed: float = 0.0
        self._sim_speed_received: bool = False

        self._imu_quat = (0.0, 0.0, 0.0, 1.0)
        self._imu_yaw_rate: float = 0.0
        self._prev_imu_yaw: Optional[float] = None
        self._prev_imu_time: Optional[float] = None
        self._ips_pos: Optional[tuple] = None

        # Dead-reckoned odometry pose
        self._odom_x: float = 0.0
        self._odom_y: float = 0.0
        self._odom_yaw: float = 0.0

        # Collision telemetry state
        self._last_collision_count: Optional[int] = None
        self._collision_until_sec: float = 0.0
        self._collision_source: str = 'none'

        # One-shot AMCL initialpose seed state (for localize:=true on any AutoDRIVE map)
        self._start_time_sec: float = self._now_sec()
        self._amcl_init_sent: bool = False
        self._amcl_init_sent_sec: float = 0.0
        self._amcl_pose_received: bool = False
        self._imu_received: bool = False

        # Cached LiDAR beam unit vectors for fast virtual obstacle ray-casting
        self._beam_cache_key = None
        self._beam_cos: Optional[np.ndarray] = None
        self._beam_sin: Optional[np.ndarray] = None

        # Moving ghost-opponent state along /global_waypoints
        self._ghost_wpnts: List[tuple] = []  # (s, x, y, psi, vx)
        self._ghost_track_len: float = 0.0
        self._ghost_s: Optional[float] = None
        self._ghost_last_t: Optional[float] = None
        self._ghost_pose: Optional[tuple] = None  # (x, y, psi)

        rate_hz = float(self.get_parameter('control_rate_hz').value)
        self.create_timer(1.0 / max(1.0, rate_hz), self._control_loop)

        self.get_logger().info(
            f'AutoDRIVE <-> F110th adapter started '
            f'(max_steer={self.max_steer_rad:.3f} rad, max_throttle={self.max_throttle:.2f}, '
            f'use_sim_speed={self.use_sim_speed}, use_gt_odom={self.use_ground_truth_odom}, '
            f'publish_odom_tf={self.publish_odom_tf}, publish_map_tf={self.publish_map_tf}, '
            f'stress={self.stress_enable})'
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _publish_static_tfs(self) -> None:
        if not self.publish_static_tf:
            return
        stamp = self.get_clock().now().to_msg()
        transforms: List[TransformStamped] = []

        # base_link -> laser (matches autodrive_bridge.py lidar offset)
        tf_laser = TransformStamped()
        tf_laser.header.stamp = stamp
        tf_laser.header.frame_id = self.base_frame_id
        tf_laser.child_frame_id = self.scan_frame_id
        tf_laser.transform.translation.x = 0.2733
        tf_laser.transform.translation.y = 0.0
        tf_laser.transform.translation.z = 0.096
        tf_laser.transform.rotation.w = 1.0
        transforms.append(tf_laser)

        # base_link -> imu_link
        tf_imu = TransformStamped()
        tf_imu.header.stamp = stamp
        tf_imu.header.frame_id = self.base_frame_id
        tf_imu.child_frame_id = self.imu_frame_id
        tf_imu.transform.translation.x = 0.08
        tf_imu.transform.translation.y = 0.0
        tf_imu.transform.translation.z = 0.055
        tf_imu.transform.rotation.w = 1.0
        transforms.append(tf_imu)

        # map -> odom identity when using ground-truth IPS odometry
        if self.use_ground_truth_odom and self.publish_map_tf:
            tf_map = TransformStamped()
            tf_map.header.stamp = stamp
            tf_map.header.frame_id = self.map_frame_id
            tf_map.child_frame_id = self.odom_frame_id
            tf_map.transform.rotation.w = 1.0
            transforms.append(tf_map)

        self.static_tf_broadcaster.sendTransform(transforms)

    def _on_drive(self, msg: AckermannDriveStamped) -> None:
        self._target_speed = float(msg.drive.speed)
        self._target_steer_rad = float(msg.drive.steering_angle)
        self._last_drive_time = self._now_sec()

    def _on_amcl_pose(self, _msg: PoseWithCovarianceStamped) -> None:
        if self._amcl_init_sent and not self._amcl_pose_received:
            self._amcl_pose_received = True
            self.get_logger().info('AMCL confirmed lock on /amcl_pose; releasing actuator hold.')

    def _on_pf_pose(self, _msg: Odometry) -> None:
        if self._amcl_init_sent and not self._amcl_pose_received:
            self._amcl_pose_received = True
            self.get_logger().info('SynPF confirmed lock on /pf/pose/odom; releasing actuator hold.')

    def _on_global_wpnts(self, msg: WpntArray) -> None:
        if not msg.wpnts or self._ghost_wpnts:
            return
        self._ghost_wpnts = [
            (float(w.s_m), float(w.x_m), float(w.y_m), float(w.psi_rad), float(w.vx_mps))
            for w in msg.wpnts
        ]
        if len(self._ghost_wpnts) >= 2:
            ds_end = math.hypot(
                self._ghost_wpnts[0][1] - self._ghost_wpnts[-1][1],
                self._ghost_wpnts[0][2] - self._ghost_wpnts[-1][2],
            )
            self._ghost_track_len = max(1.0, self._ghost_wpnts[-1][0] + ds_end)
        else:
            self._ghost_track_len = 1.0
        if self._ips_pos is not None:
            ego_idx = min(
                range(len(self._ghost_wpnts)),
                key=lambda i: math.hypot(
                    self._ghost_wpnts[i][1] - self._ips_pos[0],
                    self._ghost_wpnts[i][2] - self._ips_pos[1],
                ),
            )
            ego_s = self._ghost_wpnts[ego_idx][0]
            self._ghost_s = (ego_s + self.ghost_opponent_start_s) % self._ghost_track_len
        else:
            self._ghost_s = self.ghost_opponent_start_s % self._ghost_track_len
        self._ghost_last_t = self._now_sec()
        self.get_logger().info(
            f'Ghost opponent initialized on {len(self._ghost_wpnts)} waypoints '
            f'(L={self._ghost_track_len:.1f}m, s0={self._ghost_s:.1f}m, '
            f'speed_scale={self.ghost_opponent_speed_scale:.2f})'
        )

    def _step_ghost_opponent(self, now: float) -> Optional[tuple]:
        if not self.ghost_opponent_enable or not self._ghost_wpnts or self._ghost_s is None:
            return None
        dt = 0.0 if self._ghost_last_t is None else max(0.0, min(0.2, now - self._ghost_last_t))
        self._ghost_last_t = now
        # Binary-style / linear lookup of current waypoint by s
        idx = min(
            range(len(self._ghost_wpnts)),
            key=lambda i: abs(self._ghost_wpnts[i][0] - self._ghost_s),
        )
        _, gx, gy, gpsi, gvx = self._ghost_wpnts[idx]
        speed = max(0.5, gvx * self.ghost_opponent_speed_scale)
        self._ghost_s = (self._ghost_s + speed * dt) % self._ghost_track_len
        self._ghost_pose = (gx, gy, gpsi)
        return self._ghost_pose

    def _on_lidar(self, msg: LaserScan) -> None:
        now = self._now_sec()
        out = LaserScan()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.scan_frame_id
        out.angle_min = msg.angle_min
        out.angle_max = msg.angle_max
        out.angle_increment = msg.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        r_min = float(msg.range_min) if (math.isfinite(msg.range_min) and msg.range_min > 0.0) else 0.05
        r_max = float(msg.range_max) if (math.isfinite(msg.range_max) and msg.range_max > r_min) else 30.0
        out.range_min = r_min
        out.range_max = r_max

        ghost_pose = self._step_ghost_opponent(now)
        need_inject = (bool(self._virtual_obstacles) or ghost_pose is not None) and (
            self._ips_pos is not None
        )
        if need_inject and len(msg.ranges) > 0:
            n = len(msg.ranges)
            cache_key = (n, float(msg.angle_min), float(msg.angle_increment))
            if self._beam_cache_key != cache_key:
                angles = msg.angle_min + np.arange(n, dtype=np.float64) * msg.angle_increment
                self._beam_cos = np.cos(angles)
                self._beam_sin = np.sin(angles)
                self._beam_cache_key = cache_key

            ranges_np = np.asarray(msg.ranges, dtype=np.float64).copy()
            yaw = _yaw_from_quat(*self._imu_quat)
            lx = self._ips_pos[0] + 0.2733 * math.cos(yaw)
            ly = self._ips_pos[1] + 0.2733 * math.sin(yaw)

            for ox, oy, oyaw, hl, hw in self._virtual_obstacles:
                d_obs = _raycast_obb_into_ranges(
                    ranges_np, self._beam_cos, self._beam_sin,
                    lx, ly, yaw, ox, oy, oyaw, hl, hw, r_min, r_max,
                )
                if d_obs < 0.20:
                    self._collision_until_sec = max(self._collision_until_sec, now + 0.5)
                    self._collision_source = 'virtual_obstacle'
                    self._publish_collision_state(now)

            if ghost_pose is not None:
                gx, gy, gpsi = ghost_pose
                d_ghost = _raycast_obb_into_ranges(
                    ranges_np, self._beam_cos, self._beam_sin,
                    lx, ly, yaw, gx, gy, gpsi,
                    0.5 * self.ghost_opponent_length,
                    0.5 * self.ghost_opponent_width,
                    r_min, r_max,
                )
                if d_ghost < 0.22:
                    self._collision_until_sec = max(self._collision_until_sec, now + 0.5)
                    self._collision_source = 'ghost_opponent'
                    self._publish_collision_state(now)

            out.ranges = ranges_np.astype(np.float32).tolist()
        elif self.stress_enable and len(msg.ranges) > 0:
            ranges_np = np.asarray(msg.ranges, dtype=np.float64).copy()
            out.ranges = ranges_np.astype(np.float32).tolist()
        else:
            out.ranges = msg.ranges

        # Adversarial Sim2Real LiDAR stress: Gaussian range noise + random beam dropout
        # Preserves REP-117 +inf on open-corridor beams (only perturbs finite hits)
        if self.stress_enable and len(out.ranges) > 0:
            r_arr = np.asarray(out.ranges, dtype=np.float64)
            finite_mask = np.isfinite(r_arr) & (r_arr >= r_min) & (r_arr <= r_max)
            if self.stress_lidar_noise_std > 0.0 and np.any(finite_mask):
                r_arr[finite_mask] = np.clip(
                    r_arr[finite_mask] + self._stress_rng.normal(0.0, self.stress_lidar_noise_std, int(np.sum(finite_mask))),
                    r_min,
                    r_max,
                )
            if self.stress_lidar_dropout > 0.0 and np.any(finite_mask):
                drop_mask = finite_mask & (self._stress_rng.random(r_arr.size) < self.stress_lidar_dropout)
                r_arr[drop_mask] = np.inf
            out.ranges = r_arr.astype(np.float32).tolist()
        out.intensities = msg.intensities
        self.scan_pub.publish(out)

    def _on_imu(self, msg: Imu) -> None:
        now = self._now_sec()
        self._imu_received = True
        self._imu_quat = (
            float(msg.orientation.x),
            float(msg.orientation.y),
            float(msg.orientation.z),
            float(msg.orientation.w),
        )
        new_yaw = _yaw_from_quat(*self._imu_quat)
        raw_vyaw = float(msg.angular_velocity.z)
        # In non-GT EKF mode (wall-clock), compute wall-clock yaw rate from IMU quaternion
        # so EKF integrates exact yaw even when Unity runs < 1.0x real-time (e.g. 0.5x on macOS).
        if not self.use_ground_truth_odom and self._prev_imu_yaw is not None and self._prev_imu_time is not None:
            dt = now - self._prev_imu_time
            if dt >= 0.005:
                dyaw = math.atan2(math.sin(new_yaw - self._prev_imu_yaw), math.cos(new_yaw - self._prev_imu_yaw))
                wall_vyaw = _clamp(dyaw / dt, -8.0, 8.0)
                self._imu_yaw_rate = 0.5 * self._imu_yaw_rate + 0.5 * wall_vyaw
                self._prev_imu_yaw = new_yaw
                self._prev_imu_time = now
        else:
            self._imu_yaw_rate = raw_vyaw
            self._prev_imu_yaw = new_yaw
            self._prev_imu_time = now
        self._odom_yaw = new_yaw

        out = Imu()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.imu_frame_id
        out.orientation = msg.orientation
        out.orientation_covariance = msg.orientation_covariance
        out.angular_velocity = msg.angular_velocity
        if not self.use_ground_truth_odom:
            out.angular_velocity.z = float(self._imu_yaw_rate + (self.stress_gyro_bias if self.stress_enable else 0.0))
        elif self.stress_enable:
            out.angular_velocity.z = float(raw_vyaw + self.stress_gyro_bias)
        out.angular_velocity_covariance = msg.angular_velocity_covariance
        out.linear_acceleration = msg.linear_acceleration
        out.linear_acceleration_covariance = msg.linear_acceleration_covariance
        self.imu_raw_pub.publish(out)
        self.vesc_imu_pub.publish(out)

    def _on_sim_speed(self, msg: Float32) -> None:
        self._sim_speed = float(msg.data)
        self._sim_speed_received = True

    def _on_ips(self, msg: Point) -> None:
        self._ips_pos = (float(msg.x), float(msg.y), float(msg.z))
        self._publish_odom()

    def _on_collision_count(self, msg: Int32) -> None:
        cnt = int(msg.data)
        now = self._now_sec()
        if self._last_collision_count is not None and cnt > self._last_collision_count:
            self._collision_until_sec = now + 0.5
            self._collision_source = 'autodrive'
        self._last_collision_count = cnt
        self._publish_collision_state(now)

    def _publish_collision_state(self, now: float) -> None:
        colliding = now < self._collision_until_sec
        c_msg = Bool()
        c_msg.data = colliding
        self.collision_pub.publish(c_msg)
        s_msg = String()
        s_msg.data = self._collision_source if colliding else 'none'
        self.collision_src_pub.publish(s_msg)

    def _on_left_enc(self, msg: JointState) -> None:
        if msg.position:
            self._left_enc = float(msg.position[0])

    def _on_right_enc(self, msg: JointState) -> None:
        if msg.position:
            self._right_enc = float(msg.position[0])
            self._update_encoder_odom()

    def _update_encoder_odom(self) -> None:
        if self._left_enc is None or self._right_enc is None:
            return
        now = self._now_sec()
        avg_enc = 0.5 * (self._left_enc + self._right_enc)
        if self._prev_avg_enc is not None and self._prev_enc_time is not None:
            dt = now - self._prev_enc_time
            if dt >= 0.005:
                d_theta = avg_enc - self._prev_avg_enc
                # Guard against simulator reset jumps
                if abs(d_theta) < 50.0:
                    ds = d_theta * self.wheel_radius * (1.0 + self.stress_enc_scale_bias if self.stress_enable else 1.0)
                    raw_speed = _clamp(ds / dt, -15.0, 15.0)
                    # Slip-compensated odometry (SRC-128 / ERR-LOC-03):
                    # Bound wheel-encoder velocity slew by physical traction limits so launch wheel-spin
                    # and braking lockup cannot catapult EKF/SynPF ahead of the vehicle.
                    dv = raw_speed - self._enc_speed
                    max_up = self.max_phys_accel * dt
                    max_dn = self.max_phys_decel * dt
                    if dv > max_up:
                        filt_speed = self._enc_speed + max_up
                        self._enc_slip_active = True
                    elif dv < -max_dn:
                        filt_speed = self._enc_speed - max_dn
                        self._enc_slip_active = True
                    else:
                        filt_speed = 0.5 * self._enc_speed + 0.5 * raw_speed
                        self._enc_slip_active = False
                    self._enc_speed = filt_speed
                    ds_eff = self._enc_speed * dt
                    self._odom_x += ds_eff * math.cos(self._odom_yaw)
                    self._odom_y += ds_eff * math.sin(self._odom_yaw)
                else:
                    self._enc_speed = 0.0
                    self._enc_slip_active = False
                    self._speed_integral = 0.0
                self._prev_avg_enc = avg_enc
                self._prev_enc_time = now
                self._publish_odom()
        else:
            self._prev_avg_enc = avg_enc
            self._prev_enc_time = now

    def _publish_odom(self) -> None:
        stamp = self.get_clock().now().to_msg()
        speed = self._sim_speed if self.use_sim_speed else self._enc_speed

        if self.use_ground_truth_odom and self._ips_pos is not None:
            px, py, pz = self._ips_pos
        else:
            px, py, pz = self._odom_x, self._odom_y, 0.0

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame_id
        odom.child_frame_id = self.base_frame_id
        odom.pose.pose.position.x = px
        odom.pose.pose.position.y = py
        odom.pose.pose.position.z = pz
        odom.pose.pose.orientation.x = self._imu_quat[0]
        odom.pose.pose.orientation.y = self._imu_quat[1]
        odom.pose.pose.orientation.z = self._imu_quat[2]
        odom.pose.pose.orientation.w = self._imu_quat[3]
        odom.twist.twist.linear.x = speed
        odom.twist.twist.angular.z = self._imu_yaw_rate
        # Non-zero diagonal covariances so robot_localization EKF fuses vx/vy cleanly
        odom.pose.covariance = [
            0.05, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.05, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 1e6, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 1e6, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 1e6, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.05,
        ]
        vx_cov = 0.50 if self._enc_slip_active else 0.02
        odom.twist.covariance = [
            vx_cov, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.02, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 1e6, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 1e6, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 1e6, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.05,
        ]
        self.odom_pub.publish(odom)

        if self.publish_odom_tf:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.odom_frame_id
            t.child_frame_id = self.base_frame_id
            t.transform.translation.x = px
            t.transform.translation.y = py
            t.transform.translation.z = pz
            t.transform.rotation.x = self._imu_quat[0]
            t.transform.rotation.y = self._imu_quat[1]
            t.transform.rotation.z = self._imu_quat[2]
            t.transform.rotation.w = self._imu_quat[3]
            self.tf_broadcaster.sendTransform(t)

        if self.use_ground_truth_odom:
            gt = Odometry()
            gt.header.stamp = stamp
            gt.header.frame_id = self.map_frame_id
            gt.child_frame_id = self.base_frame_id
            gt.pose.pose.position.x = px
            gt.pose.pose.position.y = py
            gt.pose.pose.position.z = pz
            gt.pose.pose.orientation.x = self._imu_quat[0]
            gt.pose.pose.orientation.y = self._imu_quat[1]
            gt.pose.pose.orientation.z = self._imu_quat[2]
            gt.pose.pose.orientation.w = self._imu_quat[3]
            gt.twist.twist.linear.x = speed
            gt.twist.twist.angular.z = self._imu_yaw_rate
            self.gt_odom_pub.publish(gt)

    def _control_loop(self) -> None:
        now = self._now_sec()
        dt = 0.02 if self._last_ctrl_time is None else max(1e-3, min(0.1, now - self._last_ctrl_time))
        self._last_ctrl_time = now

        if self._last_collision_count is not None or self._collision_until_sec > 0.0:
            self._publish_collision_state(now)

        # Seed AMCL /initialpose until AMCL confirms lock on /amcl_pose (never touches IPS afterward)
        if self.auto_init_amcl and not self._amcl_pose_received:
            need_send = (
                not self._amcl_init_sent
                or (now - self._amcl_init_sent_sec) >= 0.8
            )
            amcl_ready = (
                self.initialpose_pub.get_subscription_count() > 0
                and (now - self._start_time_sec) >= self.auto_init_amcl_delay_s
            )
            if self._ips_pos is not None and self._imu_received and amcl_ready and need_send:
                init_msg = PoseWithCovarianceStamped()
                # stamp=0 tells Nav2 AMCL to use latest odom->base_link TF (avoids future extrapolation failure)
                init_msg.header.stamp.sec = 0
                init_msg.header.stamp.nanosec = 0
                init_msg.header.frame_id = self.map_frame_id
                init_msg.pose.pose.position.x = self._ips_pos[0]
                init_msg.pose.pose.position.y = self._ips_pos[1]
                init_msg.pose.pose.position.z = 0.0
                init_msg.pose.pose.orientation.x = self._imu_quat[0]
                init_msg.pose.pose.orientation.y = self._imu_quat[1]
                init_msg.pose.pose.orientation.z = self._imu_quat[2]
                init_msg.pose.pose.orientation.w = self._imu_quat[3]
                init_msg.pose.covariance = [
                    0.05, 0.0, 0.0, 0.0, 0.0, 0.0,
                    0.0, 0.05, 0.0, 0.0, 0.0, 0.0,
                    0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                    0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                    0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                    0.0, 0.0, 0.0, 0.0, 0.0, 0.03,
                ]
                self.initialpose_pub.publish(init_msg)
                self._amcl_init_sent = True
                self._amcl_init_sent_sec = now
                self.get_logger().info(
                    f'Published AMCL /initialpose at '
                    f'({self._ips_pos[0]:.2f}, {self._ips_pos[1]:.2f}, '
                    f'yaw={_yaw_from_quat(*self._imu_quat):.3f} rad)'
                )

        # Hold actuators at 0 until AMCL confirms lock on /amcl_pose
        if self.auto_init_amcl and not self._amcl_pose_received:
            self._speed_integral = 0.0
            self._publish_actuators(0.0, 0.0)
            return

        # ADR-005 Fail-Fast watchdog: stop if /drive is stale or never received
        if self._last_drive_time is None or (now - self._last_drive_time) > self.cmd_timeout_s:
            self._speed_integral = 0.0
            self._cmd_delay_queue.clear()
            self._last_delayed_cmd = (0.0, 0.0)
            self._publish_actuators(0.0, 0.0)
            return

        # Steering normalization: rad -> [-1, 1]
        steer_norm = _clamp(
            self.steering_sign * (self._target_steer_rad / max(1e-3, self.max_steer_rad)),
            -1.0,
            1.0,
        )

        # Speed control: braking override + feedforward + PI with anti-windup
        # Always use sim-time speed for Unity throttle PI (even in localize:=true where /odom uses
        # wall-clock _enc_speed for EKF) so corner braking is unaffected by <1.0x Unity real-time factor.
        v_meas = self._sim_speed if self._sim_speed_received else self._enc_speed
        err = self._target_speed - v_meas
        if abs(self._target_speed) < 1e-3 and abs(v_meas) < 0.05:
            self._speed_integral = 0.0
            throttle_cmd = 0.0
        elif self._target_speed < v_meas - 0.15:
            # Crisp deceleration for LATTICE / LiDARCBFShield braking commands
            self._speed_integral = 0.0
            throttle_cmd = _clamp(self.k_brake * err, self.min_throttle, self.max_throttle)
        else:
            self._speed_integral = _clamp(self._speed_integral + err * dt, -3.0, 3.0)
            throttle_raw = self.k_ff * self._target_speed + self.k_p * err + self.k_i * self._speed_integral
            throttle_cmd = _clamp(throttle_raw, self.min_throttle, self.max_throttle)

        if self.stress_enable and self.stress_delay_s > 0.0:
            self._cmd_delay_queue.append((now + self.stress_delay_s, throttle_cmd, steer_norm))
            while self._cmd_delay_queue and self._cmd_delay_queue[0][0] <= now:
                _, out_t, out_s = self._cmd_delay_queue.popleft()
                self._last_delayed_cmd = (out_t, out_s)
            self._publish_actuators(*self._last_delayed_cmd)
        else:
            self._publish_actuators(throttle_cmd, steer_norm)

    def _publish_actuators(self, throttle: float, steering: float) -> None:
        t_msg = Float32()
        t_msg.data = float(throttle)
        s_msg = Float32()
        s_msg.data = float(steering)
        self.throttle_pub.publish(t_msg)
        self.steering_pub.publish(s_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AutoDriveF110thAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            try:
                node._publish_actuators(0.0, 0.0)
            except Exception:
                pass
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
