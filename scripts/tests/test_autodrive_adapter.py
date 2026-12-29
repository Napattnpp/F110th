#!/usr/bin/env python3
"""Closed-loop ROS 2 integration test for autodrive_f110th_adapter + LATTICE stack.

Validates ``autodrive_race.launch.py launch_bridge:=false map_name:=ifac_roboracer
ctrl_algo:=LATTICE localize:=false launch_foxglove:=false`` end-to-end without
requiring the AutoDRIVE Unity simulator:

  1. TF tree: map -> base_link, map -> laser, base_link -> imu_link within 5 s.
  2. Topic rates & frame IDs (>= 15 Hz): /scan (laser, 1080 beams),
     /imu/data_raw (imu_link), /odom, /ego_racecar/odom, /car_state/odom,
     /car_state/frenet/odom, /drive.
  3. Closed-loop LATTICE commands: /autodrive/roboracer_1/{throttle,steering}_command
     finite, bounded in [-1.0, 1.0], and throttle_command > 0.01 driven by LATTICE.
  4. Collision bridge: /autodrive/roboracer_1/collision_count 0 -> 1 flips
     /sim/ego_collision to True and /sim/collision_source == 'autodrive'.
  5. Failsafe watchdog: deterministic isolated AutoDriveF110thAdapter check proving
     (0.0, 0.0) before /drive, active response on /drive, and drop to (0.0, 0.0)
     after cmd_timeout_s (0.5 s) when /drive stops.

Exits 0 with ``[AUTODRIVE ADAPTER PASS]`` iff all 5 checks pass, else exits 1.
"""

import argparse
import math
import os
import signal
import subprocess
import sys
import time
from typing import Dict, List, Optional, Tuple

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)

from ackermann_msgs.msg import AckermannDriveStamped
from f110_msgs.msg import WpntArray
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import Bool, Float32, Int32, String
from tf2_ros import Buffer, TransformListener


def _autodrive_qos() -> QoSProfile:
    """Exact QoS matching autodrive_bridge (RELIABLE, VOLATILE, KEEP_LAST, depth=1)."""
    return QoSProfile(
        durability=QoSDurabilityPolicy.VOLATILE,
        reliability=QoSReliabilityPolicy.RELIABLE,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=1,
    )


def _quat_from_yaw(yaw: float) -> Tuple[float, float, float, float]:
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


class SyntheticAutoDriveTester(Node):
    """Publishes 40 Hz synthetic AutoDRIVE telemetry and records F110th responses."""

    def __init__(self, sim_speed_mps: float = 0.8, wheel_radius_m: float = 0.059) -> None:
        super().__init__("autodrive_adapter_integration_test")
        ad_qos = _autodrive_qos()

        self.sim_speed = float(sim_speed_mps)
        self.wheel_radius = float(wheel_radius_m)
        self._dt = 0.025  # 40 Hz
        self._enc_angle = 0.0
        self._wpnts: List[Tuple[float, float, float, float]] = []  # (s, x, y, psi)
        self._track_len = 0.0
        self._s_cursor = 0.0
        self.collision_count = 0

        # Precompute 1080-beam open corridor LaserScan (4.0 m ahead, 2.0 m to sides)
        self._num_beams = 1080
        self._angle_min = -2.35619449
        self._angle_max = 2.35619449
        self._angle_inc = (self._angle_max - self._angle_min) / (self._num_beams - 1)
        self._corridor_ranges = [
            float(
                min(
                    4.0,
                    2.0 / max(abs(math.sin(self._angle_min + i * self._angle_inc)), 0.5),
                )
            )
            for i in range(self._num_beams)
        ]

        # AutoDRIVE telemetry publishers
        self.lidar_pub = self.create_publisher(LaserScan, "/autodrive/roboracer_1/lidar", ad_qos)
        self.imu_pub = self.create_publisher(Imu, "/autodrive/roboracer_1/imu", ad_qos)
        self.left_enc_pub = self.create_publisher(
            JointState, "/autodrive/roboracer_1/left_encoder", ad_qos
        )
        self.right_enc_pub = self.create_publisher(
            JointState, "/autodrive/roboracer_1/right_encoder", ad_qos
        )
        self.ips_pub = self.create_publisher(Point, "/autodrive/roboracer_1/ips", ad_qos)
        self.speed_pub = self.create_publisher(Float32, "/autodrive/roboracer_1/speed", ad_qos)
        self.coll_pub = self.create_publisher(
            Int32, "/autodrive/roboracer_1/collision_count", ad_qos
        )

        # TF buffer + listener
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Measurement state
        self.recording = False
        self.total_counts: Dict[str, int] = {
            "/scan": 0,
            "/imu/data_raw": 0,
            "/odom": 0,
            "/ego_racecar/odom": 0,
            "/car_state/odom": 0,
            "/car_state/frenet/odom": 0,
            "/drive": 0,
        }
        self.window_counts: Dict[str, int] = {k: 0 for k in self.total_counts}
        self.scan_frames: set = set()
        self.scan_beam_counts: set = set()
        self.imu_frames: set = set()

        self.throttle_samples: List[float] = []
        self.steering_samples: List[float] = []

        self.seen_collision_false = False
        self.seen_collision_true = False
        self.seen_collision_source_autodrive = False
        self.latest_collision: Optional[bool] = None
        self.latest_collision_source: str = ""

        # Subscribers
        self.create_subscription(WpntArray, "/global_waypoints", self._on_wpnts, 10)
        self.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self.create_subscription(Imu, "/imu/data_raw", self._on_imu, 10)
        self.create_subscription(Odometry, "/odom", lambda m: self._count("/odom"), 10)
        self.create_subscription(
            Odometry, "/ego_racecar/odom", lambda m: self._count("/ego_racecar/odom"), 10
        )
        self.create_subscription(
            Odometry, "/car_state/odom", lambda m: self._count("/car_state/odom"), 10
        )
        self.create_subscription(
            Odometry,
            "/car_state/frenet/odom",
            lambda m: self._count("/car_state/frenet/odom"),
            10,
        )
        self.create_subscription(
            AckermannDriveStamped, "/drive", lambda m: self._count("/drive"), 10
        )
        self.create_subscription(
            Float32, "/autodrive/roboracer_1/throttle_command", self._on_throttle, ad_qos
        )
        self.create_subscription(
            Float32, "/autodrive/roboracer_1/steering_command", self._on_steering, ad_qos
        )
        self.create_subscription(Bool, "/sim/ego_collision", self._on_ego_collision, 10)
        self.create_subscription(String, "/sim/collision_source", self._on_collision_source, 10)

        self.create_timer(self._dt, self._publish_telemetry)

    def reset_window(self) -> None:
        for k in self.window_counts:
            self.window_counts[k] = 0
        self.throttle_samples.clear()
        self.steering_samples.clear()
        self.recording = True

    def _count(self, topic: str) -> None:
        self.total_counts[topic] += 1
        if self.recording:
            self.window_counts[topic] += 1

    def _on_wpnts(self, msg: WpntArray) -> None:
        if not msg.wpnts or self._wpnts:
            return
        self._wpnts = [
            (float(w.s_m), float(w.x_m), float(w.y_m), float(w.psi_rad)) for w in msg.wpnts
        ]
        if len(self._wpnts) >= 2:
            ds_end = math.hypot(
                self._wpnts[0][1] - self._wpnts[-1][1],
                self._wpnts[0][2] - self._wpnts[-1][2],
            )
            self._track_len = max(1.0, self._wpnts[-1][0] + ds_end)
        else:
            self._track_len = 1.0
        self._s_cursor = self._wpnts[0][0]

    def _on_scan(self, msg: LaserScan) -> None:
        self._count("/scan")
        self.scan_frames.add(msg.header.frame_id.lstrip("/"))
        self.scan_beam_counts.add(len(msg.ranges))

    def _on_imu(self, msg: Imu) -> None:
        self._count("/imu/data_raw")
        self.imu_frames.add(msg.header.frame_id.lstrip("/"))

    def _on_throttle(self, msg: Float32) -> None:
        if self.recording:
            self.throttle_samples.append(float(msg.data))

    def _on_steering(self, msg: Float32) -> None:
        if self.recording:
            self.steering_samples.append(float(msg.data))

    def _on_ego_collision(self, msg: Bool) -> None:
        val = bool(msg.data)
        self.latest_collision = val
        if val:
            self.seen_collision_true = True
        else:
            self.seen_collision_false = True

    def _on_collision_source(self, msg: String) -> None:
        self.latest_collision_source = str(msg.data)
        if self.latest_collision_source == "autodrive":
            self.seen_collision_source_autodrive = True

    def _current_pose_along_track(self) -> Tuple[float, float, float, float]:
        if not self._wpnts:
            return (0.0, 0.0, 0.0, 0.0)
        self._s_cursor = (self._s_cursor + self.sim_speed * self._dt) % self._track_len
        # Find nearest waypoint to _s_cursor
        idx = min(range(len(self._wpnts)), key=lambda i: abs(self._wpnts[i][0] - self._s_cursor))
        nxt = (idx + 1) % len(self._wpnts)
        _, x, y, psi = self._wpnts[idx]
        _, _, _, psi_next = self._wpnts[nxt]
        dpsi = math.atan2(math.sin(psi_next - psi), math.cos(psi_next - psi))
        ds = max(0.05, math.hypot(self._wpnts[nxt][1] - x, self._wpnts[nxt][2] - y))
        yaw_rate = (dpsi / ds) * self.sim_speed
        return (x, y, psi, yaw_rate)

    def _publish_telemetry(self) -> None:
        stamp = self.get_clock().now().to_msg()
        x, y, yaw, yaw_rate = self._current_pose_along_track()
        qx, qy, qz, qw = _quat_from_yaw(yaw)

        # 1. IPS position
        ips = Point()
        ips.x = float(x)
        ips.y = float(y)
        ips.z = 0.0
        self.ips_pub.publish(ips)

        # 2. IMU
        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = "imu"
        imu.orientation.x = qx
        imu.orientation.y = qy
        imu.orientation.z = qz
        imu.orientation.w = qw
        imu.angular_velocity.z = float(yaw_rate)
        imu.linear_acceleration.z = 9.81
        self.imu_pub.publish(imu)

        # 3. Encoders
        self._enc_angle += (self.sim_speed * self._dt) / max(1e-3, self.wheel_radius)
        left = JointState()
        left.header.stamp = stamp
        left.name = ["left_encoder"]
        left.position = [float(self._enc_angle)]
        self.left_enc_pub.publish(left)

        right = JointState()
        right.header.stamp = stamp
        right.name = ["right_encoder"]
        right.position = [float(self._enc_angle)]
        self.right_enc_pub.publish(right)

        # 4. Speed
        spd = Float32()
        spd.data = float(self.sim_speed)
        self.speed_pub.publish(spd)

        # 5. LiDAR
        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = "lidar"
        scan.angle_min = self._angle_min
        scan.angle_max = self._angle_max
        scan.angle_increment = self._angle_inc
        scan.range_min = 0.06
        scan.range_max = 10.0
        scan.ranges = self._corridor_ranges
        self.lidar_pub.publish(scan)

        # 6. Collision count
        coll = Int32()
        coll.data = int(self.collision_count)
        self.coll_pub.publish(coll)


def _run_watchdog_only() -> int:
    """Deterministic standalone failsafe watchdog verification on AutoDriveF110thAdapter."""
    from autodrive_f110th_adapter.adapter_node import AutoDriveF110thAdapter

    remaps = [
        "--ros-args",
        "-r",
        "/drive:=/_wd_test/drive",
        "-r",
        "/autodrive/roboracer_1/throttle_command:=/_wd_test/throttle_command",
        "-r",
        "/autodrive/roboracer_1/steering_command:=/_wd_test/steering_command",
        "-r",
        "/autodrive/roboracer_1/speed:=/_wd_test/speed",
        "-r",
        "/autodrive/roboracer_1/lidar:=/_wd_test/lidar",
        "-r",
        "/autodrive/roboracer_1/imu:=/_wd_test/imu",
        "-r",
        "/autodrive/roboracer_1/left_encoder:=/_wd_test/left_encoder",
        "-r",
        "/autodrive/roboracer_1/right_encoder:=/_wd_test/right_encoder",
        "-r",
        "/autodrive/roboracer_1/ips:=/_wd_test/ips",
        "-r",
        "/autodrive/roboracer_1/collision_count:=/_wd_test/collision_count",
        "-r",
        "/scan:=/_wd_test/scan",
        "-r",
        "/odom:=/_wd_test/odom",
        "-r",
        "/ego_racecar/odom:=/_wd_test/ego_racecar_odom",
        "-r",
        "/imu/data_raw:=/_wd_test/imu_data_raw",
        "-r",
        "/vesc/sensors/imu/raw:=/_wd_test/vesc_imu_raw",
        "-r",
        "/sim/ego_collision:=/_wd_test/ego_collision",
        "-r",
        "/sim/collision_source:=/_wd_test/collision_source",
        "-p",
        "publish_static_tf:=false",
        "-p",
        "publish_odom_tf:=false",
        "-p",
        "use_sim_speed:=true",
    ]
    rclpy.init(args=remaps)
    adapter = AutoDriveF110thAdapter()
    probe = Node("autodrive_watchdog_probe")
    ad_qos = _autodrive_qos()

    drive_pub = probe.create_publisher(AckermannDriveStamped, "/_wd_test/drive", 10)
    speed_pub = probe.create_publisher(Float32, "/_wd_test/speed", ad_qos)

    throttles: List[Tuple[float, float]] = []
    steerings: List[Tuple[float, float]] = []
    t0 = time.monotonic()

    probe.create_subscription(
        Float32,
        "/_wd_test/throttle_command",
        lambda m: throttles.append((time.monotonic() - t0, float(m.data))),
        ad_qos,
    )
    probe.create_subscription(
        Float32,
        "/_wd_test/steering_command",
        lambda m: steerings.append((time.monotonic() - t0, float(m.data))),
        ad_qos,
    )

    executor = SingleThreadedExecutor()
    executor.add_node(adapter)
    executor.add_node(probe)

    try:
        # Phase 1 (0.0 -> 0.30s): No /drive published -> must command (0.0, 0.0)
        while time.monotonic() - t0 < 0.30:
            executor.spin_once(timeout_sec=0.01)

        init_t = [v for ts, v in throttles if ts < 0.28]
        init_s = [v for ts, v in steerings if ts < 0.28]

        # Phase 2 (0.30 -> 0.65s): Publish /drive (v=3.0, steer=0.25) -> non-zero output
        t_drive_start = time.monotonic()
        while time.monotonic() - t_drive_start < 0.35:
            spd = Float32()
            spd.data = 0.2
            speed_pub.publish(spd)
            cmd = AckermannDriveStamped()
            cmd.header.stamp = probe.get_clock().now().to_msg()
            cmd.drive.speed = 3.0
            cmd.drive.steering_angle = 0.25
            drive_pub.publish(cmd)
            executor.spin_once(timeout_sec=0.01)

        t_drive_stop = time.monotonic() - t0
        active_t = [v for ts, v in throttles if 0.35 <= ts <= t_drive_stop]
        active_s = [v for ts, v in steerings if 0.35 <= ts <= t_drive_stop]

        # Phase 3 (stop /drive for 0.85s > 0.5s cmd_timeout_s): must drop back to (0.0, 0.0)
        t_wait = time.monotonic()
        while time.monotonic() - t_wait < 0.85:
            executor.spin_once(timeout_sec=0.01)

        post_t = [v for ts, v in throttles if ts >= t_drive_stop + 0.60]
        post_s = [v for ts, v in steerings if ts >= t_drive_stop + 0.60]

        ok_init = bool(init_t) and all(abs(v) < 1e-6 for v in init_t) and all(
            abs(v) < 1e-6 for v in init_s
        )
        ok_active = (
            bool(active_t)
            and max(active_t) > 0.05
            and bool(active_s)
            and max(abs(v) for v in active_s) > 0.10
        )
        ok_timeout = (
            bool(post_t)
            and all(abs(v) < 1e-6 for v in post_t)
            and bool(post_s)
            and all(abs(v) < 1e-6 for v in post_s)
        )

        print(
            f"WATCHDOG_DETAIL: init_zero={ok_init} (n={len(init_t)}), "
            f"active_ok={ok_active} (max_t={max(active_t) if active_t else 0.0:.3f}, "
            f"max_s={max(abs(v) for v in active_s) if active_s else 0.0:.3f}), "
            f"timeout_zero={ok_timeout} (n={len(post_t)})"
        )
        return 0 if (ok_init and ok_active and ok_timeout) else 1
    finally:
        executor.shutdown()
        probe.destroy_node()
        adapter.destroy_node()
        rclpy.shutdown()


def _run_virtual_obs_and_amcl_check() -> int:
    """Verify virtual Q2 OBB ray-casting, REP-117 +inf preservation, /odom covariance, and AMCL /initialpose."""
    import json
    import numpy as np
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from autodrive_f110th_adapter.adapter_node import AutoDriveF110thAdapter, _raycast_obb_into_ranges

    # 1. Pure math check on _raycast_obb_into_ranges (1081 beams, +inf open corridor)
    n = 1081
    angles = np.linspace(-2.35619, 2.35619, n)
    ranges = np.full(n, np.inf, dtype=np.float64)
    # Place 0.50m x 0.35m Q2 box centered at x=2.25, y=0.0 -> front face at x=2.00m from laser at (0,0,0)
    dist = _raycast_obb_into_ranges(
        ranges, np.cos(angles), np.sin(angles),
        0.0, 0.0, 0.0,
        2.25, 0.0, 0.0, 0.25, 0.175,
        0.06, 10.0,
    )
    center_hit = float(ranges[n // 2])
    side_inf_preserved = bool(math.isinf(ranges[0]) and math.isinf(ranges[-1]))
    math_ok = abs(center_hit - 2.0) < 0.02 and abs(dist - 2.0) < 0.02 and side_inf_preserved

    # 2. Live node check: auto_init_amcl + /odom non-zero twist covariance + virtual box ray-cast
    obs_spec = "2.5233,0.0,0.0,0.50,0.35"
    remaps = [
        "--ros-args",
        "-r", "/autodrive/roboracer_1/lidar:=/_vo_test/lidar",
        "-r", "/autodrive/roboracer_1/imu:=/_vo_test/imu",
        "-r", "/autodrive/roboracer_1/ips:=/_vo_test/ips",
        "-r", "/autodrive/roboracer_1/left_encoder:=/_vo_test/left_enc",
        "-r", "/autodrive/roboracer_1/right_encoder:=/_vo_test/right_enc",
        "-r", "/autodrive/roboracer_1/speed:=/_vo_test/speed",
        "-r", "/autodrive/roboracer_1/collision_count:=/_vo_test/coll",
        "-r", "/autodrive/roboracer_1/throttle_command:=/_vo_test/throttle",
        "-r", "/autodrive/roboracer_1/steering_command:=/_vo_test/steering",
        "-r", "/scan:=/_vo_test/scan",
        "-r", "/odom:=/_vo_test/odom",
        "-r", "/ego_racecar/odom:=/_vo_test/gt_odom",
        "-r", "/imu/data_raw:=/_vo_test/imu_raw",
        "-r", "/vesc/sensors/imu/raw:=/_vo_test/vesc_imu",
        "-r", "/sim/ego_collision:=/_vo_test/ego_coll",
        "-r", "/sim/collision_source:=/_vo_test/coll_src",
        "-r", "/initialpose:=/_vo_test/initialpose",
        "-p", "publish_static_tf:=false",
        "-p", "publish_odom_tf:=false",
        "-p", "use_ground_truth_odom:=false",
        "-p", "auto_init_amcl:=true",
        "-p", "auto_init_amcl_delay_s:=0.2",
        "-p", f"virtual_obstacles_json:={obs_spec}",
    ]
    rclpy.init(args=remaps)
    adapter = AutoDriveF110thAdapter()
    probe = Node("autodrive_virtual_obs_probe")
    ad_qos = _autodrive_qos()

    lidar_pub = probe.create_publisher(LaserScan, "/_vo_test/lidar", ad_qos)
    imu_pub = probe.create_publisher(Imu, "/_vo_test/imu", ad_qos)
    ips_pub = probe.create_publisher(Point, "/_vo_test/ips", ad_qos)

    got_scans: List[LaserScan] = []
    got_odoms: List[Odometry] = []
    got_inits: List[PoseWithCovarianceStamped] = []
    probe.create_subscription(LaserScan, "/_vo_test/scan", lambda m: got_scans.append(m), 10)
    probe.create_subscription(Odometry, "/_vo_test/odom", lambda m: got_odoms.append(m), 10)
    probe.create_subscription(PoseWithCovarianceStamped, "/_vo_test/initialpose", lambda m: got_inits.append(m), 10)

    executor = SingleThreadedExecutor()
    executor.add_node(adapter)
    executor.add_node(probe)
    try:
        t0 = time.monotonic()
        while time.monotonic() - t0 < 0.6:
            stamp = probe.get_clock().now().to_msg()
            ips = Point()
            ips.x, ips.y, ips.z = 0.0, 0.0, 0.0
            ips_pub.publish(ips)
            imu = Imu()
            imu.header.stamp = stamp
            imu.orientation.w = 1.0
            imu_pub.publish(imu)
            scan = LaserScan()
            scan.header.stamp = stamp
            scan.header.frame_id = "lidar"
            scan.angle_min = -2.35619
            scan.angle_max = 2.35619
            scan.angle_increment = (2.35619 * 2.0) / 1080.0
            scan.range_min = 0.06
            scan.range_max = 10.0
            scan.ranges = [float("inf")] * 1081
            lidar_pub.publish(scan)
            executor.spin_once(timeout_sec=0.02)

        scan_ok = False
        if got_scans:
            r_last = got_scans[-1].ranges
            # Laser is at x=+0.2733, box center at 2.5233 (half_l=0.25) -> front face at 2.2733 -> range=2.00m
            scan_ok = abs(r_last[540] - 2.0) < 0.03 and math.isinf(r_last[0]) and math.isinf(r_last[-1])
        cov_ok = bool(got_odoms) and got_odoms[-1].twist.covariance[0] > 0.0
        init_ok = len(got_inits) == 1 and abs(got_inits[0].pose.pose.position.x - 0.0) < 1e-3

        print(
            f"VIRTUAL_OBS_DETAIL: math_ok={math_ok} (hit={center_hit:.3f}m, +inf={side_inf_preserved}), "
            f"scan_ok={scan_ok}, cov_ok={cov_ok}, amcl_init_ok={init_ok} (n_init={len(got_inits)})"
        )
        return 0 if (math_ok and scan_ok and cov_ok and init_ok) else 1
    finally:
        executor.shutdown()
        probe.destroy_node()
        adapter.destroy_node()
        rclpy.shutdown()


def _run_stress_check() -> int:
    """Verify adversarial STRESS=true LiDAR noise/dropout, gyro bias, and actuation delay queue."""
    from autodrive_f110th_adapter.adapter_node import AutoDriveF110thAdapter

    remaps = [
        "--ros-args",
        "-r", "/drive:=/_st_test/drive",
        "-r", "/autodrive/roboracer_1/lidar:=/_st_test/lidar",
        "-r", "/autodrive/roboracer_1/imu:=/_st_test/imu",
        "-r", "/autodrive/roboracer_1/ips:=/_st_test/ips",
        "-r", "/autodrive/roboracer_1/left_encoder:=/_st_test/left_enc",
        "-r", "/autodrive/roboracer_1/right_encoder:=/_st_test/right_enc",
        "-r", "/autodrive/roboracer_1/speed:=/_st_test/speed",
        "-r", "/autodrive/roboracer_1/collision_count:=/_st_test/coll",
        "-r", "/autodrive/roboracer_1/throttle_command:=/_st_test/throttle",
        "-r", "/autodrive/roboracer_1/steering_command:=/_st_test/steering",
        "-r", "/scan:=/_st_test/scan",
        "-r", "/odom:=/_st_test/odom",
        "-r", "/ego_racecar/odom:=/_st_test/gt_odom",
        "-r", "/imu/data_raw:=/_st_test/imu_raw",
        "-r", "/vesc/sensors/imu/raw:=/_st_test/vesc_imu",
        "-r", "/sim/ego_collision:=/_st_test/ego_coll",
        "-r", "/sim/collision_source:=/_st_test/coll_src",
        "-p", "publish_static_tf:=false",
        "-p", "publish_odom_tf:=false",
        "-p", "use_ground_truth_odom:=true",
        "-p", "stress_enable:=true",
        "-p", "stress_delay_ms:=120.0",
        "-p", "stress_lidar_dropout:=0.10",
        "-p", "stress_lidar_noise_std:=0.05",
        "-p", "stress_gyro_bias:=0.05",
        "-p", "stress_seed:=7",
    ]
    rclpy.init(args=remaps)
    adapter = AutoDriveF110thAdapter()
    probe = Node("autodrive_stress_probe")
    ad_qos = _autodrive_qos()

    drive_pub = probe.create_publisher(AckermannDriveStamped, "/_st_test/drive", 10)
    lidar_pub = probe.create_publisher(LaserScan, "/_st_test/lidar", ad_qos)
    imu_pub = probe.create_publisher(Imu, "/_st_test/imu", ad_qos)
    speed_pub = probe.create_publisher(Float32, "/_st_test/speed", ad_qos)

    got_scans: List[LaserScan] = []
    got_imus: List[Imu] = []
    got_throttles: List[Tuple[float, float]] = []
    t0 = time.monotonic()

    probe.create_subscription(LaserScan, "/_st_test/scan", lambda m: got_scans.append(m), 10)
    probe.create_subscription(Imu, "/_st_test/imu_raw", lambda m: got_imus.append(m), 10)
    probe.create_subscription(
        Float32,
        "/_st_test/throttle",
        lambda m: got_throttles.append((time.monotonic() - t0, float(m.data))),
        ad_qos,
    )

    executor = SingleThreadedExecutor()
    executor.add_node(adapter)
    executor.add_node(probe)
    try:
        while time.monotonic() - t0 < 0.35:
            stamp = probe.get_clock().now().to_msg()
            spd = Float32(); spd.data = 0.2
            speed_pub.publish(spd)
            cmd = AckermannDriveStamped()
            cmd.header.stamp = stamp
            cmd.drive.speed = 3.0
            cmd.drive.steering_angle = 0.2
            drive_pub.publish(cmd)
            imu = Imu(); imu.header.stamp = stamp; imu.orientation.w = 1.0; imu.angular_velocity.z = 0.0
            imu_pub.publish(imu)
            sc = LaserScan()
            sc.header.stamp = stamp; sc.header.frame_id = "lidar"
            sc.angle_min = -2.35619; sc.angle_max = 2.35619; sc.angle_increment = 4.71238 / 1080.0
            sc.range_min = 0.06; sc.range_max = 10.0
            sc.ranges = [3.0] * 1000 + [float("inf")] * 81
            lidar_pub.publish(sc)
            executor.spin_once(timeout_sec=0.015)

        # Verify: (1) early throttle (<80ms) held at 0 by 120ms delay, later (>160ms) > 0.05
        early_t = [v for ts, v in got_throttles if ts < 0.08]
        late_t = [v for ts, v in got_throttles if ts > 0.16]
        delay_ok = bool(early_t) and all(abs(v) < 1e-6 for v in early_t) and bool(late_t) and max(late_t) > 0.05

        # Verify: (2) LiDAR dropout + noise on finite beams while preserving tail +inf
        scan_ok = False
        if got_scans:
            r = got_scans[-1].ranges
            dropped = sum(1 for x in r[:1000] if math.isinf(x))
            perturbed = sum(1 for x in r[:1000] if math.isfinite(x) and abs(x - 3.0) > 1e-4)
            tail_inf = all(math.isinf(x) for x in r[1000:])
            scan_ok = (30 <= dropped <= 200) and (perturbed > 500) and tail_inf

        # Verify: (3) Gyro bias applied (+0.05 rad/s)
        gyro_ok = bool(got_imus) and abs(got_imus[-1].angular_velocity.z - 0.05) < 1e-3

        print(
            f"STRESS_DETAIL: delay_ok={delay_ok}, scan_ok={scan_ok}, gyro_ok={gyro_ok}"
        )
        return 0 if (delay_ok and scan_ok and gyro_ok) else 1
    finally:
        executor.shutdown()
        probe.destroy_node()
        adapter.destroy_node()
        rclpy.shutdown()


def _detect_running_stack(timeout_s: float = 1.2) -> bool:
    """Return True if autodrive_f110th_adapter is already active on the ROS graph."""
    probe = Node("autodrive_stack_detector")
    try:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(probe, timeout_sec=0.1)
            names = probe.get_node_names()
            if "autodrive_f110th_adapter" in names:
                return True
        return False
    finally:
        probe.destroy_node()


def _terminate_proc_group(proc: subprocess.Popen) -> None:
    if proc.poll() is not None:
        return
    try:
        pgid = os.getpgid(proc.pid)
    except ProcessLookupError:
        return
    for sig, wait_s in ((signal.SIGINT, 4.0), (signal.SIGTERM, 2.0), (signal.SIGKILL, 1.0)):
        if proc.poll() is not None:
            return
        try:
            os.killpg(pgid, sig)
        except ProcessLookupError:
            return
        try:
            proc.wait(timeout=wait_s)
            return
        except subprocess.TimeoutExpired:
            continue


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Closed-loop ROS 2 integration test for autodrive_f110th_adapter"
    )
    parser.add_argument(
        "--launch-mode",
        choices=("auto", "always", "never"),
        default="auto",
        help="auto: launch autodrive_race.launch.py if adapter not running; always/never override",
    )
    parser.add_argument("--map-name", default="ifac_roboracer", help="Map name when auto-launching")
    parser.add_argument("--ctrl-algo", default="LATTICE", help="Controller algo when auto-launching")
    parser.add_argument(
        "--ready-timeout",
        type=float,
        default=15.0,
        help="Max seconds to wait for LATTICE /drive & /car_state/frenet/odom warmup",
    )
    parser.add_argument(
        "--measure-sec",
        type=float,
        default=3.0,
        help="Steady-state measurement window duration in seconds",
    )
    parser.add_argument(
        "--min-hz",
        type=float,
        default=15.0,
        help="Minimum required publish rate [Hz] for core bridged topics",
    )
    parser.add_argument(
        "--watchdog-only",
        action="store_true",
        help="Internal mode: run only the isolated standalone watchdog check",
    )
    parser.add_argument(
        "--virtual-obs-only",
        action="store_true",
        help="Internal mode: run virtual Q2 obstacle ray-casting, REP-117 +inf, and AMCL init check",
    )
    parser.add_argument(
        "--stress-only",
        action="store_true",
        help="Internal mode: verify adversarial STRESS=true delay, LiDAR dropout/noise, and gyro bias",
    )
    args = parser.parse_args()

    if args.watchdog_only:
        return _run_watchdog_only()
    if args.virtual_obs_only:
        return _run_virtual_obs_and_amcl_check()
    if args.stress_only:
        return _run_stress_check()

    rclpy.init()
    launched_proc: Optional[subprocess.Popen] = None
    tester: Optional[SyntheticAutoDriveTester] = None
    failed_checks: List[str] = []

    try:
        should_launch = args.launch_mode == "always"
        if args.launch_mode == "auto":
            already_up = _detect_running_stack(timeout_s=1.2)
            should_launch = not already_up
            print(
                f"[INFO] Stack discovery: autodrive_f110th_adapter "
                f"{'already running (attaching)' if already_up else 'not found (auto-launching)'}"
            )

        if should_launch:
            launch_cmd = [
                "ros2",
                "launch",
                "autodrive_f110th_adapter",
                "autodrive_race.launch.py",
                "launch_bridge:=false",
                f"map_name:={args.map_name}",
                f"ctrl_algo:={args.ctrl_algo}",
                "localize:=false",
                "launch_foxglove:=false",
            ]
            print("[INFO] Launching:", " ".join(launch_cmd))
            launched_proc = subprocess.Popen(
                launch_cmd,
                preexec_fn=os.setsid,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )

        tester = SyntheticAutoDriveTester(sim_speed_mps=0.8)

        # If we auto-launched, give the launch process up to 6 s to bring up adapter_node
        if should_launch:
            t_boot = time.monotonic()
            while time.monotonic() - t_boot < 6.0:
                rclpy.spin_once(tester, timeout_sec=0.05)
                if "autodrive_f110th_adapter" in tester.get_node_names():
                    break

        # ---- Check 1: TF tree within 5.0 s + warmup wait for LATTICE ----
        tf_pairs = [
            ("map", "base_link"),
            ("map", "laser"),
            ("base_link", "imu_link"),
        ]
        tf_resolved: Dict[Tuple[str, str], bool] = {pair: False for pair in tf_pairs}
        t_start = time.monotonic()
        tf_deadline = t_start + 5.0
        ready_deadline = t_start + args.ready_timeout
        tf_checked = False
        stack_ready = False

        while time.monotonic() < ready_deadline:
            rclpy.spin_once(tester, timeout_sec=0.02)
            now = time.monotonic()

            if not tf_checked:
                for parent, child in tf_pairs:
                    if not tf_resolved[(parent, child)]:
                        try:
                            tester.tf_buffer.lookup_transform(parent, child, rclpy.time.Time())
                            tf_resolved[(parent, child)] = True
                        except Exception:
                            pass
                if all(tf_resolved.values()) or now >= tf_deadline:
                    tf_checked = True

            if (
                tf_checked
                and (now - t_start) >= 1.0
                and tester.total_counts["/drive"] >= 5
                and tester.total_counts["/car_state/frenet/odom"] >= 5
                and tester.total_counts["/scan"] >= 5
                and bool(tester._wpnts)
            ):
                stack_ready = True
                break

        tf_ok = all(tf_resolved.values())
        tf_summary = ", ".join(
            f"{p}->{c}:{'OK' if ok else 'MISSING'}" for (p, c), ok in tf_resolved.items()
        )
        if tf_ok:
            print(f"[PASS] TF tree resolved within 5 s ({tf_summary})")
        else:
            msg = f"TF tree incomplete within 5 s ({tf_summary})"
            print(f"[FAIL] {msg}")
            failed_checks.append(msg)

        # ---- Check 2 & 3: Steady-state rates, frames, and LATTICE commands ----
        tester.reset_window()
        t_win_start = time.monotonic()
        while time.monotonic() - t_win_start < args.measure_sec:
            rclpy.spin_once(tester, timeout_sec=0.01)
        win_elapsed = max(1e-3, time.monotonic() - t_win_start)
        tester.recording = False

        rates = {t: c / win_elapsed for t, c in tester.window_counts.items()}
        rate_failures: List[str] = []
        for topic, hz in rates.items():
            if hz < args.min_hz:
                rate_failures.append(f"{topic}={hz:.1f}Hz<{args.min_hz:.0f}Hz")

        scan_frame_ok = "laser" in tester.scan_frames
        scan_beams_ok = 1080 in tester.scan_beam_counts
        imu_frame_ok = "imu_link" in tester.imu_frames
        if not scan_frame_ok:
            rate_failures.append(f"/scan frame_id={sorted(tester.scan_frames)} != 'laser'")
        if not scan_beams_ok:
            rate_failures.append(f"/scan beams={sorted(tester.scan_beam_counts)} != 1080")
        if not imu_frame_ok:
            rate_failures.append(f"/imu/data_raw frame_id={sorted(tester.imu_frames)} != 'imu_link'")

        rates_str = ", ".join(f"{t}={hz:.1f}Hz" for t, hz in rates.items())
        if not rate_failures:
            print(
                f"[PASS] Topic rates & frames (stack_ready={stack_ready}, {rates_str}; "
                f"scan_frame=laser, beams=1080, imu_frame=imu_link)"
            )
        else:
            msg = f"Topic rates/frames failed: {'; '.join(rate_failures)} | measured: {rates_str}"
            print(f"[FAIL] {msg}")
            failed_checks.append(msg)

        # Closed-loop LATTICE command check
        t_vals = tester.throttle_samples
        s_vals = tester.steering_samples
        cmd_failures: List[str] = []
        if len(t_vals) < 10:
            cmd_failures.append(f"throttle_command samples={len(t_vals)} < 10")
        if len(s_vals) < 10:
            cmd_failures.append(f"steering_command samples={len(s_vals)} < 10")
        if t_vals and not all(math.isfinite(v) and -1.0 <= v <= 1.0 for v in t_vals):
            cmd_failures.append("throttle_command out of [-1.0, 1.0] or non-finite")
        if s_vals and not all(math.isfinite(v) and -1.0 <= v <= 1.0 for v in s_vals):
            cmd_failures.append("steering_command out of [-1.0, 1.0] or non-finite")
        max_throttle = max(t_vals) if t_vals else 0.0
        min_throttle = min(t_vals) if t_vals else 0.0
        max_abs_steer = max((abs(v) for v in s_vals), default=0.0)
        if max_throttle <= 0.01:
            cmd_failures.append(f"max throttle_command={max_throttle:.4f} <= 0.01 (no forward drive)")

        if not cmd_failures:
            print(
                f"[PASS] Closed-loop LATTICE commands (n_throttle={len(t_vals)}, "
                f"throttle=[{min_throttle:.3f}, {max_throttle:.3f}], "
                f"n_steer={len(s_vals)}, max|steer|={max_abs_steer:.3f})"
            )
        else:
            msg = f"Closed-loop commands failed: {'; '.join(cmd_failures)}"
            print(f"[FAIL] {msg}")
            failed_checks.append(msg)

        # ---- Check 4: Collision telemetry bridge (0 -> 1) ----
        tester.seen_collision_true = False
        tester.seen_collision_source_autodrive = False
        tester.collision_count = 1
        t_coll = time.monotonic()
        while time.monotonic() - t_coll < 1.5:
            rclpy.spin_once(tester, timeout_sec=0.01)
            if tester.seen_collision_true and tester.seen_collision_source_autodrive:
                break

        if tester.seen_collision_true and tester.seen_collision_source_autodrive:
            print(
                "[PASS] Collision bridge (collision_count 0->1 -> "
                "/sim/ego_collision=True, /sim/collision_source='autodrive')"
            )
        else:
            msg = (
                f"Collision bridge failed (seen_true={tester.seen_collision_true}, "
                f"seen_source_autodrive={tester.seen_collision_source_autodrive}, "
                f"latest=({tester.latest_collision}, '{tester.latest_collision_source}'))"
            )
            print(f"[FAIL] {msg}")
            failed_checks.append(msg)

    finally:
        if tester is not None:
            tester.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if launched_proc is not None:
            _terminate_proc_group(launched_proc)

    # ---- Check 5: Deterministic isolated failsafe watchdog (0.5 s stale /drive) ----
    wd_env = dict(os.environ)
    wd_res = subprocess.run(
        [sys.executable, os.path.abspath(__file__), "--watchdog-only"],
        env=wd_env,
        capture_output=True,
        text=True,
        timeout=15.0,
    )
    wd_detail = (wd_res.stdout or "").strip().splitlines()
    wd_summary = wd_detail[-1] if wd_detail else (wd_res.stderr or "").strip()
    if wd_res.returncode == 0:
        print(f"[PASS] Failsafe watchdog ({wd_summary})")
    else:
        msg = f"Failsafe watchdog failed (rc={wd_res.returncode}): {wd_summary}"
        print(f"[FAIL] {msg}")
        failed_checks.append(msg)

    # ---- Check 6: Virtual Q2 box & ghost-opponent ray-casting + REP-117 +inf ----
    vr_res = subprocess.run(
        [sys.executable, os.path.abspath(__file__), "--virtual-obs-only"],
        env=wd_env,
        capture_output=True,
        text=True,
        timeout=15.0,
    )
    vr_detail = (vr_res.stdout or "").strip().splitlines()
    vr_summary = vr_detail[-1] if vr_detail else (vr_res.stderr or "").strip()
    if vr_res.returncode == 0:
        print(f"[PASS] Virtual obstacle & AMCL init ({vr_summary})")
    else:
        msg = f"Virtual obstacle & AMCL init failed (rc={vr_res.returncode}): {vr_summary}"
        print(f"[FAIL] {msg}")
        failed_checks.append(msg)

    # ---- Check 7: Adversarial Sim2Real fault injection (STRESS=true) ----
    st_res = subprocess.run(
        [sys.executable, os.path.abspath(__file__), "--stress-only"],
        env=wd_env,
        capture_output=True,
        text=True,
        timeout=15.0,
    )
    st_detail = (st_res.stdout or "").strip().splitlines()
    st_summary = st_detail[-1] if st_detail else (st_res.stderr or "").strip()
    if st_res.returncode == 0:
        print(f"[PASS] Adversarial Sim2Real stress ({st_summary})")
    else:
        msg = f"Adversarial Sim2Real stress failed (rc={st_res.returncode}): {st_summary}"
        print(f"[FAIL] {msg}")
        failed_checks.append(msg)

    if not failed_checks:
        print("[AUTODRIVE ADAPTER PASS] All 7 checks passed.")
        return 0

    print(f"[AUTODRIVE ADAPTER FAIL] {len(failed_checks)} check(s) failed:")
    for item in failed_checks:
        print(f"  - {item}")
    return 1


if __name__ == "__main__":
    sys.exit(main())
