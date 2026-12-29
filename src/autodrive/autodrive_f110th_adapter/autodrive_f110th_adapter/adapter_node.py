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
from geometry_msgs.msg import Point, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import Bool, Float32, Int32, String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def _yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class AutoDriveF110thAdapter(Node):
    def __init__(self) -> None:
        super().__init__('autodrive_f110th_adapter')

        # Vehicle & control parameters
        self.declare_parameter('max_steer_rad', 0.5236)
        self.declare_parameter('steering_sign', 1.0)
        self.declare_parameter('wheel_radius', 0.059)
        self.declare_parameter('k_ff', 0.025)
        self.declare_parameter('k_p', 0.045)
        self.declare_parameter('k_i', 0.012)
        self.declare_parameter('k_brake', 0.18)
        self.declare_parameter('max_throttle', 0.25)
        self.declare_parameter('min_throttle', -0.60)
        self.declare_parameter('cmd_timeout_s', 0.5)
        self.declare_parameter('control_rate_hz', 50.0)
        self.declare_parameter('use_sim_speed', False)
        self.declare_parameter('use_ground_truth_odom', False)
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
        self.max_throttle = float(self.get_parameter('max_throttle').value)
        self.min_throttle = float(self.get_parameter('min_throttle').value)
        self.cmd_timeout_s = float(self.get_parameter('cmd_timeout_s').value)
        self.use_sim_speed = bool(self.get_parameter('use_sim_speed').value)
        self.use_ground_truth_odom = bool(self.get_parameter('use_ground_truth_odom').value)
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
        self._sim_speed: float = 0.0

        self._imu_quat = (0.0, 0.0, 0.0, 1.0)
        self._imu_yaw_rate: float = 0.0
        self._ips_pos: Optional[tuple] = None

        # Dead-reckoned odometry pose
        self._odom_x: float = 0.0
        self._odom_y: float = 0.0
        self._odom_yaw: float = 0.0

        # Collision telemetry state
        self._last_collision_count: Optional[int] = None
        self._collision_until_sec: float = 0.0

        rate_hz = float(self.get_parameter('control_rate_hz').value)
        self.create_timer(1.0 / max(1.0, rate_hz), self._control_loop)

        self.get_logger().info(
            f'AutoDRIVE <-> F110th adapter started '
            f'(max_steer={self.max_steer_rad:.3f} rad, max_throttle={self.max_throttle:.2f}, '
            f'use_sim_speed={self.use_sim_speed}, use_gt_odom={self.use_ground_truth_odom}, '
            f'publish_odom_tf={self.publish_odom_tf}, publish_map_tf={self.publish_map_tf})'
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

    def _on_lidar(self, msg: LaserScan) -> None:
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
        out.ranges = msg.ranges
        out.intensities = msg.intensities
        self.scan_pub.publish(out)

    def _on_imu(self, msg: Imu) -> None:
        self._imu_quat = (
            float(msg.orientation.x),
            float(msg.orientation.y),
            float(msg.orientation.z),
            float(msg.orientation.w),
        )
        self._imu_yaw_rate = float(msg.angular_velocity.z)
        self._odom_yaw = _yaw_from_quat(*self._imu_quat)

        out = Imu()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.imu_frame_id
        out.orientation = msg.orientation
        out.orientation_covariance = msg.orientation_covariance
        out.angular_velocity = msg.angular_velocity
        out.angular_velocity_covariance = msg.angular_velocity_covariance
        out.linear_acceleration = msg.linear_acceleration
        out.linear_acceleration_covariance = msg.linear_acceleration_covariance
        self.imu_raw_pub.publish(out)
        self.vesc_imu_pub.publish(out)

    def _on_sim_speed(self, msg: Float32) -> None:
        self._sim_speed = float(msg.data)

    def _on_ips(self, msg: Point) -> None:
        self._ips_pos = (float(msg.x), float(msg.y), float(msg.z))
        self._publish_odom()

    def _on_collision_count(self, msg: Int32) -> None:
        cnt = int(msg.data)
        now = self._now_sec()
        if self._last_collision_count is not None and cnt > self._last_collision_count:
            self._collision_until_sec = now + 0.5
        self._last_collision_count = cnt
        self._publish_collision_state(now)

    def _publish_collision_state(self, now: float) -> None:
        colliding = now < self._collision_until_sec
        c_msg = Bool()
        c_msg.data = colliding
        self.collision_pub.publish(c_msg)
        s_msg = String()
        s_msg.data = 'autodrive' if colliding else 'none'
        self.collision_src_pub.publish(s_msg)

    def _on_left_enc(self, msg: JointState) -> None:
        if msg.position:
            self._left_enc = float(msg.position[0])
            self._update_encoder_odom()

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
            if dt > 1e-4:
                d_theta = avg_enc - self._prev_avg_enc
                # Guard against simulator reset jumps
                if abs(d_theta) < 50.0:
                    ds = d_theta * self.wheel_radius
                    raw_speed = ds / dt
                    self._enc_speed = 0.6 * self._enc_speed + 0.4 * raw_speed
                    self._odom_x += ds * math.cos(self._odom_yaw)
                    self._odom_y += ds * math.sin(self._odom_yaw)
                else:
                    self._enc_speed = 0.0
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

        if self._last_collision_count is not None:
            self._publish_collision_state(now)

        # ADR-005 Fail-Fast watchdog: stop if /drive is stale or never received
        if self._last_drive_time is None or (now - self._last_drive_time) > self.cmd_timeout_s:
            self._speed_integral = 0.0
            self._publish_actuators(0.0, 0.0)
            return

        # Steering normalization: rad -> [-1, 1]
        steer_norm = _clamp(
            self.steering_sign * (self._target_steer_rad / max(1e-3, self.max_steer_rad)),
            -1.0,
            1.0,
        )

        # Speed control: braking override + feedforward + PI with anti-windup
        v_meas = self._sim_speed if self.use_sim_speed else self._enc_speed
        err = self._target_speed - v_meas
        if abs(self._target_speed) < 1e-3 and abs(v_meas) < 0.05:
            self._speed_integral = 0.0
            throttle_cmd = 0.0
        elif self._target_speed < v_meas - 0.25:
            # Crisp deceleration for LATTICE / LiDARCBFShield braking commands
            self._speed_integral = 0.0
            throttle_cmd = _clamp(self.k_brake * err, self.min_throttle, self.max_throttle)
        else:
            self._speed_integral = _clamp(self._speed_integral + err * dt, -3.0, 3.0)
            throttle_raw = self.k_ff * self._target_speed + self.k_p * err + self.k_i * self._speed_integral
            throttle_cmd = _clamp(throttle_raw, self.min_throttle, self.max_throttle)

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
