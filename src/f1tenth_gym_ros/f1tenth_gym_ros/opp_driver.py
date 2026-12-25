"""Pure-pursuit opponent driver with reactive /opp_scan obstacle avoidance."""
import math
from typing import List, Optional, Tuple

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from f110_msgs.msg import WpntArray
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class OppDriver(Node):
    """Drives the simulated opponent vehicle along centerline or global waypoints."""

    def __init__(self) -> None:
        super().__init__("opp_driver")
        self.declare_parameter("speed_scale", 0.55)
        self.declare_parameter("traj_type", "centerline")
        self.declare_parameter("lookahead_m", 1.2)
        self.declare_parameter("wheelbase_m", 0.3302)
        self.declare_parameter("max_steer_rad", 0.4189)
        self.declare_parameter("odom_topic", "/opp_racecar/odom")
        self.declare_parameter("drive_topic", "/opp_drive")
        self.declare_parameter("scan_topic", "/opp_scan")
        self.declare_parameter("opp_avoid_obstacles", True)
        self.declare_parameter("avoid_trigger_dist_m", 2.0)
        self.declare_parameter("avoid_stop_dist_m", 0.50)
        self.declare_parameter("avoid_max_lat_offset_m", 0.65)

        self.speed_scale = float(self.get_parameter("speed_scale").value)
        self.traj_type = str(self.get_parameter("traj_type").value).strip().lower()
        self.lookahead_m = float(self.get_parameter("lookahead_m").value)
        self.wheelbase_m = float(self.get_parameter("wheelbase_m").value)
        self.max_steer_rad = float(self.get_parameter("max_steer_rad").value)
        self.opp_avoid_obstacles = bool(self.get_parameter("opp_avoid_obstacles").value)
        self.avoid_trigger_dist_m = float(self.get_parameter("avoid_trigger_dist_m").value)
        self.avoid_stop_dist_m = float(self.get_parameter("avoid_stop_dist_m").value)
        self.avoid_max_lat_offset_m = float(self.get_parameter("avoid_max_lat_offset_m").value)

        self.waypoints: List[Tuple[float, float, float]] = []
        self.has_primary_traj = False
        self.pose = None
        self.latest_scan: Optional[LaserScan] = None
        self._scan_angle_key: Optional[Tuple[int, float, float]] = None
        self._scan_angles: Optional[np.ndarray] = None
        self._scan_cos: Optional[np.ndarray] = None
        self._scan_sin: Optional[np.ndarray] = None
        self._last_avoid_dir: float = 0.0
        self._smoothed_lat_offset: float = 0.0

        if self.traj_type in ("shortest_path", "sp", "shortest"):
            primary_topic = "/global_waypoints/shortest_path"
        elif self.traj_type in ("minimum_curvature", "iqp", "mincurv", "raceline"):
            primary_topic = "/global_waypoints"
        else:
            primary_topic = "/centerline_waypoints"

        self.create_subscription(WpntArray, primary_topic, self._primary_traj_cb, 10)
        if primary_topic != "/global_waypoints":
            self.create_subscription(WpntArray, "/global_waypoints", self._fallback_traj_cb, 10)
        self.create_subscription(Odometry, str(self.get_parameter("odom_topic").value), self._odom_cb, 10)
        self.create_subscription(LaserScan, str(self.get_parameter("scan_topic").value), self._scan_cb, 10)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, str(self.get_parameter("drive_topic").value), 10)
        self.add_on_set_parameters_callback(self._on_params)
        self.create_timer(0.025, self._control_step)

    def _on_params(self, params) -> SetParametersResult:
        for p in params:
            if p.name == "speed_scale":
                self.speed_scale = float(p.value)
            elif p.name == "lookahead_m":
                self.lookahead_m = float(p.value)
            elif p.name == "wheelbase_m":
                self.wheelbase_m = float(p.value)
            elif p.name == "max_steer_rad":
                self.max_steer_rad = float(p.value)
            elif p.name == "opp_avoid_obstacles":
                self.opp_avoid_obstacles = bool(p.value)
            elif p.name == "avoid_trigger_dist_m":
                self.avoid_trigger_dist_m = float(p.value)
            elif p.name == "avoid_stop_dist_m":
                self.avoid_stop_dist_m = float(p.value)
            elif p.name == "avoid_max_lat_offset_m":
                self.avoid_max_lat_offset_m = float(p.value)
        return SetParametersResult(successful=True)

    def _primary_traj_cb(self, msg: WpntArray) -> None:
        if msg.wpnts:
            self.waypoints = [(w.x_m, w.y_m, max(0.8, w.vx_mps)) for w in msg.wpnts]
            self.has_primary_traj = True

    def _fallback_traj_cb(self, msg: WpntArray) -> None:
        if not self.has_primary_traj and msg.wpnts:
            self.waypoints = [(w.x_m, w.y_m, max(0.8, w.vx_mps)) for w in msg.wpnts]

    def _odom_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, yaw)

    def _scan_cb(self, msg: LaserScan) -> None:
        self.latest_scan = msg

    def _compute_reactive_avoidance(self) -> Tuple[float, float]:
        """Return (lat_offset_m, speed_factor) from /opp_scan reactive corridor check."""
        if not self.opp_avoid_obstacles or self.latest_scan is None or not self.latest_scan.ranges:
            self._smoothed_lat_offset *= 0.8
            if abs(self._smoothed_lat_offset) < 1e-3:
                self._smoothed_lat_offset = 0.0
            self._last_avoid_dir = 0.0
            return self._smoothed_lat_offset, 1.0

        scan = self.latest_scan
        ranges = np.asarray(scan.ranges, dtype=np.float64)
        n = ranges.shape[0]
        key = (n, float(scan.angle_min), float(scan.angle_max))
        if self._scan_angle_key != key:
            angles = np.linspace(scan.angle_min, scan.angle_max, n, dtype=np.float64)
            self._scan_angles = angles
            self._scan_cos = np.cos(angles)
            self._scan_sin = np.sin(angles)
            self._scan_angle_key = key

        angles = self._scan_angles
        cos_a = self._scan_cos
        sin_a = self._scan_sin

        r_min = max(0.05, float(scan.range_min))
        r_max = float(scan.range_max) if scan.range_max > 0.0 else 30.0
        valid = np.isfinite(ranges) & (ranges >= r_min) & (ranges <= r_max)
        if not np.any(valid):
            self._smoothed_lat_offset *= 0.8
            return self._smoothed_lat_offset, 1.0

        x_f = ranges * cos_a
        y_f = ranges * sin_a

        # Tight bumper corridor for emergency brake (car half-width 0.155m + 0.085m margin)
        stop_mask = valid & (x_f > 0.0) & (np.abs(y_f) <= 0.24)
        stop_clear = float(np.min(x_f[stop_mask])) if np.any(stop_mask) else r_max

        # Forward avoidance corridor: catches obstacles ahead without clipping parallel sidewalls
        corridor_mask = valid & (x_f > 0.0) & (
            (np.abs(y_f) <= 0.32) | (np.abs(angles) <= math.radians(15.0))
        )
        front_clear = float(np.min(ranges[corridor_mask])) if np.any(corridor_mask) else r_max

        stop_dist = max(0.15, self.avoid_stop_dist_m)
        trigger_dist = max(stop_dist + 0.25, self.avoid_trigger_dist_m)

        # Emergency brake when blocked immediately ahead
        if stop_clear < stop_dist or front_clear < stop_dist:
            self._smoothed_lat_offset *= 0.9
            return self._smoothed_lat_offset, 0.0

        if front_clear >= trigger_dist:
            self._smoothed_lat_offset *= 0.80
            if abs(self._smoothed_lat_offset) < 1e-3:
                self._smoothed_lat_offset = 0.0
            if front_clear > trigger_dist + 0.3:
                self._last_avoid_dir = 0.0
            return self._smoothed_lat_offset, 1.0

        # Evaluate left vs right side openness to steer smoothly toward the wider open side
        left_mask = valid & (angles >= math.radians(15.0)) & (angles <= math.radians(75.0))
        right_mask = valid & (angles <= math.radians(-15.0)) & (angles >= math.radians(-75.0))
        left_open = (
            float(np.percentile(np.minimum(ranges[left_mask], 4.0), 40))
            if np.any(left_mask)
            else 4.0
        )
        right_open = (
            float(np.percentile(np.minimum(ranges[right_mask], 4.0), 40))
            if np.any(right_mask)
            else 4.0
        )

        # Hysteresis prevents left/right oscillation on dead-center obstacles
        hyst = 0.15
        if self._last_avoid_dir > 0.0:
            avoid_dir = -1.0 if (right_open > left_open + hyst) else 1.0
        elif self._last_avoid_dir < 0.0:
            avoid_dir = 1.0 if (left_open > right_open + hyst) else -1.0
        else:
            avoid_dir = 1.0 if left_open >= right_open else -1.0
        self._last_avoid_dir = avoid_dir

        # Clamp lateral push if chosen side already has a close sidewall
        if avoid_dir > 0.0:
            side_mask = valid & (angles >= math.radians(35.0)) & (angles <= math.radians(95.0))
        else:
            side_mask = valid & (angles <= math.radians(-35.0)) & (angles >= math.radians(-95.0))
        side_clear = float(np.min(ranges[side_mask])) if np.any(side_mask) else 4.0
        wall_scale = float(np.clip((side_clear - 0.28) / 0.32, 0.0, 1.0))

        urgency = float(np.clip((trigger_dist - front_clear) / (trigger_dist - stop_dist), 0.0, 1.0))
        desired_offset = avoid_dir * self.avoid_max_lat_offset_m * urgency * wall_scale
        self._smoothed_lat_offset = 0.65 * self._smoothed_lat_offset + 0.35 * desired_offset

        speed_factor = 0.25 + 0.75 * (1.0 - urgency)
        return self._smoothed_lat_offset, float(speed_factor)

    def _control_step(self) -> None:
        if self.pose is None or not self.waypoints:
            return
        x, y, yaw = self.pose
        pts = np.asarray([(w[0], w[1]) for w in self.waypoints], dtype=np.float64)
        dists = np.hypot(pts[:, 0] - x, pts[:, 1] - y)
        nearest = int(np.argmin(dists))
        n = len(self.waypoints)

        v_ref = max(0.8, self.waypoints[nearest][2] * self.speed_scale)
        la = min(1.0, max(0.45, 0.40 + 0.18 * v_ref))
        target_idx = nearest
        for offset in range(1, n):
            idx = (nearest + offset) % n
            if dists[idx] >= la:
                target_idx = idx
                break

        tx, ty, tv = self.waypoints[target_idx]
        dx = tx - x
        dy = ty - y
        local_x = dx * math.cos(yaw) + dy * math.sin(yaw)
        local_y = -dx * math.sin(yaw) + dy * math.cos(yaw)

        lat_offset, speed_factor = self._compute_reactive_avoidance()
        local_y_adj = local_y + lat_offset

        ld_sq = max(1e-4, local_x * local_x + local_y_adj * local_y_adj)
        steer = math.atan2(2.0 * self.wheelbase_m * local_y_adj, ld_sq)
        steer = max(-self.max_steer_rad, min(self.max_steer_rad, steer))

        cmd = AckermannDriveStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.drive.steering_angle = float(steer)
        cmd.drive.speed = float(tv * self.speed_scale * speed_factor)
        self.drive_pub.publish(cmd)


def main() -> None:
    rclpy.init()
    node = OppDriver()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
