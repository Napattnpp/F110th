"""Pure-pursuit opponent driver for native multi-agent f1tenth_gym_ros."""
import math
from typing import List, Tuple

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from f110_msgs.msg import WpntArray
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node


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

        self.speed_scale = float(self.get_parameter("speed_scale").value)
        self.traj_type = str(self.get_parameter("traj_type").value).strip().lower()
        self.lookahead_m = float(self.get_parameter("lookahead_m").value)
        self.wheelbase_m = float(self.get_parameter("wheelbase_m").value)
        self.max_steer_rad = float(self.get_parameter("max_steer_rad").value)

        self.waypoints: List[Tuple[float, float, float]] = []
        self.has_primary_traj = False
        self.pose = None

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
        ld_sq = max(1e-4, local_x * local_x + local_y * local_y)
        steer = math.atan2(2.0 * self.wheelbase_m * local_y, ld_sq)
        steer = max(-self.max_steer_rad, min(self.max_steer_rad, steer))

        cmd = AckermannDriveStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.drive.steering_angle = float(steer)
        cmd.drive.speed = float(tv * self.speed_scale)
        self.drive_pub.publish(cmd)


def main() -> None:
    rclpy.init()
    node = OppDriver()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
