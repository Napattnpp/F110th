# MIT License
#
# Copyright (c) 2026 F110th Team

"""Lightweight 2D LiDAR scan-to-scan odometry node using Point-to-Line ICP."""

from collections import deque
from dataclasses import dataclass
import math
import time
from typing import Optional, Tuple

import numpy as np
from scipy.spatial import cKDTree


@dataclass
class ScanOdomResult:
    """Result of a single scan-to-scan registration step."""

    dx: float
    dy: float
    dtheta: float
    vx: float
    vy: float
    vyaw: float
    cov_vx: float
    cov_vy: float
    cov_vyaw: float
    num_correspondences: int
    iterations: int
    converged: bool
    degenerate_x: bool
    elapsed_ms: float


class ScanToScanOdom:
    """Fast 2D Point-to-Line Gauss-Newton ICP with IMU yaw-rate prior.

    Transforms scan points into ``base_link`` using ``(laser_offset_x, laser_offset_y)``,
    estimates local 2D surface normals from ordered scan neighbors, and solves a
    robust Cauchy-weighted 3-DOF Gauss-Newton problem at ~1-3 ms per scan.
    """

    def __init__(
        self,
        laser_offset_x: float = 0.165,
        laser_offset_y: float = 0.0,
        min_range: float = 0.15,
        max_range: float = 12.0,
        max_points: int = 360,
        max_neighbor_dist: float = 0.45,
        max_iterations: int = 10,
        max_correspondence_dist: float = 0.5,
        huber_sigma: float = 0.05,
        min_correspondences: int = 15,
        imu_yaw_weight: float = 200.0,
        prior_trans_weight: float = 0.05,
        min_range_noise_std: float = 0.02,
        min_vel_cov: float = 0.01,
        max_vel_cov: float = 25.0,
        degeneracy_hessian_thresh: float = 4.0,
        degeneracy_ratio_thresh: float = 0.05,
        vel_window_size: int = 4,
        max_step_translation: float = 1.0,
        max_linear_speed: float = 15.0,
        max_angular_speed: float = 8.0,
    ) -> None:
        self.laser_offset_x = float(laser_offset_x)
        self.laser_offset_y = float(laser_offset_y)
        self.min_range = float(min_range)
        self.max_range = float(max_range)
        self.max_points = int(max_points)
        self.max_neighbor_dist = float(max_neighbor_dist)
        self.max_iterations = int(max_iterations)
        self.max_correspondence_dist = float(max_correspondence_dist)
        self.huber_sigma = float(huber_sigma)
        self.min_correspondences = int(min_correspondences)
        self.imu_yaw_weight = float(imu_yaw_weight)
        self.prior_trans_weight = float(prior_trans_weight)
        self.min_range_noise_std = float(min_range_noise_std)
        self.min_vel_cov = float(min_vel_cov)
        self.max_vel_cov = float(max_vel_cov)
        self.degeneracy_hessian_thresh = float(degeneracy_hessian_thresh)
        self.degeneracy_ratio_thresh = float(degeneracy_ratio_thresh)
        self.max_step_translation = float(max_step_translation)
        self.max_linear_speed = float(max_linear_speed)
        self.max_angular_speed = float(max_angular_speed)

        self._prev_pts: Optional[np.ndarray] = None
        self._prev_normals: Optional[np.ndarray] = None
        self._prev_tree: Optional[cKDTree] = None
        self._prev_stamp: Optional[float] = None
        self._prev_sub_ranges: Optional[np.ndarray] = None
        self._prev_vx: float = 0.0
        self._prev_vy: float = 0.0
        self._prev_vyaw: float = 0.0
        self._vel_win: deque = deque(maxlen=max(1, int(vel_window_size)))

        # Cached beam angles for fixed scan geometry
        self._cached_n: int = 0
        self._cached_angle_min: float = 0.0
        self._cached_angle_inc: float = 0.0
        self._cached_stride: int = 1
        self._cached_cos: Optional[np.ndarray] = None
        self._cached_sin: Optional[np.ndarray] = None

    def reset(self) -> None:
        """Reset reference scan and velocity history."""
        self._prev_pts = None
        self._prev_normals = None
        self._prev_tree = None
        self._prev_stamp = None
        self._prev_sub_ranges = None
        self._prev_vx = 0.0
        self._prev_vy = 0.0
        self._prev_vyaw = 0.0
        self._vel_win.clear()

    def _get_trig_tables(
        self, n_beams: int, angle_min: float, angle_increment: float
    ) -> Tuple[int, np.ndarray, np.ndarray]:
        stride = max(1, n_beams // self.max_points)
        if (
            self._cached_n != n_beams
            or self._cached_angle_min != angle_min
            or self._cached_angle_inc != angle_increment
            or self._cached_stride != stride
            or self._cached_cos is None
        ):
            idx = np.arange(0, n_beams, stride, dtype=np.float64)
            angles = angle_min + idx * angle_increment
            self._cached_n = n_beams
            self._cached_angle_min = angle_min
            self._cached_angle_inc = angle_increment
            self._cached_stride = stride
            self._cached_cos = np.cos(angles)
            self._cached_sin = np.sin(angles)
        return stride, self._cached_cos, self._cached_sin

    def extract_points_and_normals(
        self,
        ranges: np.ndarray,
        angle_min: float,
        angle_increment: float,
        scan_range_max: Optional[float] = None,
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Convert 1D LaserScan ranges to 2D base_link points and unit normals.

        Returns:
            all_pts: (M, 2) valid points in base_link frame.
            ref_pts: (K, 2) subset of points that have reliable surface normals.
            ref_normals: (K, 2) unit surface normals corresponding to ref_pts.
        """
        r_arr = np.asarray(ranges, dtype=np.float64)
        n_beams = r_arr.shape[0]
        if n_beams == 0:
            empty = np.empty((0, 2), dtype=np.float64)
            return empty, empty, empty

        stride, cos_a, sin_a = self._get_trig_tables(n_beams, angle_min, angle_increment)
        r_sub = r_arr[::stride]
        # Exclude max-range no-return rays (which form a fake arc moving with the robot)
        eff_max_range = self.max_range
        if scan_range_max is not None and math.isfinite(scan_range_max) and scan_range_max > 0.0:
            eff_max_range = min(eff_max_range, float(scan_range_max))
        eff_max_range = max(self.min_range + 0.1, eff_max_range - 0.05)

        valid = np.isfinite(r_sub) & (r_sub >= self.min_range) & (r_sub < eff_max_range)
        if not np.any(valid):
            empty = np.empty((0, 2), dtype=np.float64)
            return empty, empty, empty

        r_val = r_sub[valid]
        x = r_val * cos_a[valid] + self.laser_offset_x
        y = r_val * sin_a[valid] + self.laser_offset_y
        pts = np.column_stack((x, y))

        n_pts = pts.shape[0]
        if n_pts < 3:
            empty = np.empty((0, 2), dtype=np.float64)
            return pts, empty, empty

        # Compute segment vectors between consecutive valid points
        diffs = pts[1:] - pts[:-1]
        seg_lens = np.hypot(diffs[:, 0], diffs[:, 1])
        seg_ok = (seg_lens > 1e-4) & (seg_lens < self.max_neighbor_dist)

        # For interior point i (1..n_pts-2): use central difference if both adjacent
        # segments are continuous, otherwise fall back to one-sided continuous segment.
        left_ok = np.zeros(n_pts, dtype=bool)
        right_ok = np.zeros(n_pts, dtype=bool)
        left_ok[1:] = seg_ok
        right_ok[:-1] = seg_ok

        tangents = np.zeros((n_pts, 2), dtype=np.float64)
        both = left_ok & right_ok
        only_left = left_ok & ~right_ok
        only_right = ~left_ok & right_ok

        if np.any(both):
            idx = np.nonzero(both)[0]
            tangents[idx] = pts[idx + 1] - pts[idx - 1]
        if np.any(only_left):
            idx = np.nonzero(only_left)[0]
            tangents[idx] = pts[idx] - pts[idx - 1]
        if np.any(only_right):
            idx = np.nonzero(only_right)[0]
            tangents[idx] = pts[idx + 1] - pts[idx]

        t_norm = np.hypot(tangents[:, 0], tangents[:, 1])
        has_normal = (both | only_left | only_right) & (t_norm > 1e-4)

        ref_pts = pts[has_normal]
        t_valid = tangents[has_normal] / t_norm[has_normal, np.newaxis]
        # Rotate tangent 90 deg to obtain unit normal
        ref_normals = np.column_stack((-t_valid[:, 1], t_valid[:, 0]))
        return pts, ref_pts, ref_normals

    def update(
        self,
        ranges: np.ndarray,
        angle_min: float,
        angle_increment: float,
        stamp_sec: float,
        imu_dtheta: Optional[float] = None,
        scan_range_max: Optional[float] = None,
    ) -> Optional[ScanOdomResult]:
        """Register a new scan against the previous scan and return twist estimate."""
        t0_wall = time.perf_counter()

        pts, ref_pts, ref_normals = self.extract_points_and_normals(
            ranges, angle_min, angle_increment, scan_range_max=scan_range_max
        )
        r_arr = np.asarray(ranges, dtype=np.float64)
        stride, _, _ = self._get_trig_tables(r_arr.shape[0], angle_min, angle_increment) if r_arr.shape[0] > 0 else (1, None, None)
        r_sub = r_arr[::stride] if r_arr.shape[0] > 0 else r_arr

        # First scan or invalid dt: initialize reference and return None
        if self._prev_tree is None or self._prev_stamp is None:
            if ref_pts.shape[0] >= self.min_correspondences:
                self._prev_pts = ref_pts
                self._prev_normals = ref_normals
                self._prev_tree = cKDTree(ref_pts)
                self._prev_stamp = float(stamp_sec)
                self._prev_sub_ranges = r_sub.copy()
            return None

        dt = float(stamp_sec) - self._prev_stamp
        if dt <= 1e-4 or dt > 1.0:
            # Time jump or duplicate timestamp; reset reference cleanly
            if ref_pts.shape[0] >= self.min_correspondences:
                self._prev_pts = ref_pts
                self._prev_normals = ref_normals
                self._prev_tree = cKDTree(ref_pts)
                self._prev_stamp = float(stamp_sec)
                self._prev_sub_ranges = r_sub.copy()
            self._vel_win.clear()
            return None

        # Skip bitwise-duplicate consecutive scans while moving (e.g. simulator republishing stale scan)
        if (
            self._prev_sub_ranges is not None
            and self._prev_sub_ranges.shape == r_sub.shape
            and dt < 0.3
            and (abs(self._prev_vx) > 0.15 or abs(self._prev_vyaw) > 0.05)
        ):
            f_cur = np.isfinite(r_sub)
            f_prev = np.isfinite(self._prev_sub_ranges)
            if np.array_equal(f_cur, f_prev) and (
                not np.any(f_cur)
                or float(np.max(np.abs(r_sub[f_cur] - self._prev_sub_ranges[f_cur]))) < 1e-6
            ):
                return None

        if pts.shape[0] < self.min_correspondences:
            return None

        # Initial guess: IMU yaw prior + constant-velocity translation prior
        if imu_dtheta is not None and math.isfinite(imu_dtheta):
            theta = float(imu_dtheta)
            use_imu = True
        else:
            theta = float(np.clip(self._prev_vyaw * dt, -1.0, 1.0))
            use_imu = False

        half_th = 0.5 * theta
        ch, sh = math.cos(half_th), math.sin(half_th)
        vx_dt = self._prev_vx * dt
        vy_dt = self._prev_vy * dt
        tx_prior = ch * vx_dt - sh * vy_dt
        ty_prior = sh * vx_dt + ch * vy_dt
        step_norm = math.hypot(tx_prior, ty_prior)
        if step_norm > self.max_step_translation:
            scale = self.max_step_translation / step_norm
            tx_prior *= scale
            ty_prior *= scale

        tx, ty = tx_prior, ty_prior
        prev_pts = self._prev_pts
        prev_normals = self._prev_normals
        prev_tree = self._prev_tree

        sigma_sq = self.huber_sigma * self.huber_sigma
        converged = False
        n_corr = 0
        iters_used = 0
        H_data = np.zeros((3, 3), dtype=np.float64)
        last_residuals = np.empty(0, dtype=np.float64)

        for it in range(self.max_iterations):
            iters_used = it + 1
            c = math.cos(theta)
            s = math.sin(theta)

            # Rotate current scan points by theta and translate by (tx, ty)
            px_rot = c * pts[:, 0] - s * pts[:, 1]
            py_rot = s * pts[:, 0] + c * pts[:, 1]
            transformed = np.column_stack((px_rot + tx, py_rot + ty))

            # Tighten correspondence gate slightly after initial coarse alignment
            corr_dist = (
                self.max_correspondence_dist
                if it < 2
                else max(0.25, 0.6 * self.max_correspondence_dist)
            )
            dists, nn_idx = prev_tree.query(
                transformed, k=1, distance_upper_bound=corr_dist
            )
            matched = np.isfinite(dists)
            n_corr = int(np.count_nonzero(matched))
            if n_corr < self.min_correspondences:
                break

            m_idx = nn_idx[matched]
            q = prev_pts[m_idx]
            n = prev_normals[m_idx]
            p_tr = transformed[matched]
            prx = px_rot[matched]
            pry = py_rot[matched]

            # Point-to-line signed residuals: e_i = n_i . (p'_i - q_i)
            diff = p_tr - q
            e = n[:, 0] * diff[:, 0] + n[:, 1] * diff[:, 1]
            last_residuals = e

            # Cauchy robust weights
            w = 1.0 / (1.0 + (e * e) / sigma_sq)

            # Jacobian rows: [nx, ny, -nx * pry + ny * prx]
            j_th = -n[:, 0] * pry + n[:, 1] * prx
            J = np.column_stack((n[:, 0], n[:, 1], j_th))

            Jw = J * w[:, np.newaxis]
            H_data = Jw.T @ J
            b = -(Jw.T @ e)

            # Regularized system with soft prior toward predicted motion
            H = H_data.copy()
            H[0, 0] += self.prior_trans_weight
            H[1, 1] += self.prior_trans_weight
            H[2, 2] += 1e-3
            b[0] -= self.prior_trans_weight * (tx - tx_prior)
            b[1] -= self.prior_trans_weight * (ty - ty_prior)

            if use_imu and self.imu_yaw_weight > 0.0:
                H[2, 2] += self.imu_yaw_weight
                b[2] -= self.imu_yaw_weight * (theta - float(imu_dtheta))

            try:
                delta = np.linalg.solve(H, b)
            except np.linalg.LinAlgError:
                break

            tx += float(delta[0])
            ty += float(delta[1])
            theta += float(delta[2])

            if (
                abs(delta[0]) < 1e-4
                and abs(delta[1]) < 1e-4
                and abs(delta[2]) < 1e-4
            ):
                converged = True
                break

        # Update reference scan for next iteration
        if ref_pts.shape[0] >= self.min_correspondences:
            self._prev_pts = ref_pts
            self._prev_normals = ref_normals
            self._prev_tree = cKDTree(ref_pts)
            self._prev_stamp = float(stamp_sec)
            self._prev_sub_ranges = r_sub.copy()

        # Convert displacement in frame_{k-1} to midpoint body-frame velocity
        half_th_est = 0.5 * theta
        ch_e, sh_e = math.cos(half_th_est), math.sin(half_th_est)
        dx_body = ch_e * tx + sh_e * ty
        dy_body = -sh_e * tx + ch_e * ty

        vx = dx_body / dt
        vy = dy_body / dt
        vyaw = theta / dt

        # Sanity clamp against extreme outlier jumps
        speed = math.hypot(vx, vy)
        if speed > self.max_linear_speed or abs(vyaw) > self.max_angular_speed:
            vx = self._prev_vx
            vy = self._prev_vy
            vyaw = float(imu_dtheta) / dt if use_imu else self._prev_vyaw
            cov_vx = self.max_vel_cov
            cov_vy = self.max_vel_cov
            cov_vyaw = self.max_vel_cov
            degenerate_x = True
            self._vel_win.clear()
        else:
            # Degeneracy-aware covariance from unregularized Gauss-Newton Hessian
            if last_residuals.size >= self.min_correspondences:
                mad = float(np.median(np.abs(last_residuals)))
                sigma_e = max(self.min_range_noise_std, 1.4826 * mad)
            else:
                sigma_e = 0.25

            H_reg = H_data + np.diag([1e-4, 1e-4, 1e-4])
            try:
                cov_delta = (sigma_e * sigma_e) * np.linalg.inv(H_reg)
            except np.linalg.LinAlgError:
                cov_delta = np.diag([1.0, 1.0, 1.0])

            inv_dt2 = 1.0 / (dt * dt)
            h_trace = max(1e-6, float(H_data[0, 0] + H_data[1, 1]))
            degenerate_x = bool(
                H_data[0, 0] < self.degeneracy_hessian_thresh
                or (H_data[0, 0] / h_trace) < self.degeneracy_ratio_thresh
            )

            cov_vx = float(
                np.clip(cov_delta[0, 0] * inv_dt2, self.min_vel_cov, self.max_vel_cov)
            )
            cov_vy = float(
                np.clip(cov_delta[1, 1] * inv_dt2, self.min_vel_cov, self.max_vel_cov)
            )
            cov_vyaw = float(
                np.clip(cov_delta[2, 2] * inv_dt2, self.min_vel_cov, self.max_vel_cov)
            )
            if degenerate_x:
                cov_vx = self.max_vel_cov
                self._vel_win.clear()
            else:
                self._vel_win.append((dx_body, dy_body, theta, dt))
                tot_dt = sum(item[3] for item in self._vel_win)
                vx = sum(item[0] for item in self._vel_win) / tot_dt
                vy = sum(item[1] for item in self._vel_win) / tot_dt
                vyaw = sum(item[2] for item in self._vel_win) / tot_dt

            self._prev_vx = vx
            self._prev_vy = vy
            self._prev_vyaw = vyaw

        elapsed_ms = (time.perf_counter() - t0_wall) * 1000.0
        return ScanOdomResult(
            dx=tx,
            dy=ty,
            dtheta=theta,
            vx=vx,
            vy=vy,
            vyaw=vyaw,
            cov_vx=cov_vx,
            cov_vy=cov_vy,
            cov_vyaw=cov_vyaw,
            num_correspondences=n_corr,
            iterations=iters_used,
            converged=converged,
            degenerate_x=degenerate_x,
            elapsed_ms=elapsed_ms,
        )


def _stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _yaw_to_quat(yaw: float) -> Tuple[float, float, float, float]:
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, LaserScan

    _ROS2_AVAILABLE = True
except ImportError:  # pragma: no cover - allows pure-Python unit tests outside ROS 2
    _ROS2_AVAILABLE = False


if _ROS2_AVAILABLE:

    class LidarOdomNode(Node):
        """ROS 2 node publishing 2D LiDAR scan-to-scan odometry on /lidar_odom."""

        def __init__(self) -> None:
            super().__init__('lidar_odom_node')

            self.declare_parameter('scan_topic', '/scan')
            self.declare_parameter('imu_topic', '/imu/data_raw')
            self.declare_parameter('odom_topic', '/lidar_odom')
            self.declare_parameter('odom_frame_id', 'odom')
            self.declare_parameter('base_frame_id', 'base_link')
            self.declare_parameter('laser_offset_x', 0.165)
            self.declare_parameter('laser_offset_y', 0.0)
            self.declare_parameter('min_range', 0.15)
            self.declare_parameter('max_range', 12.0)
            self.declare_parameter('max_points', 360)
            self.declare_parameter('max_iterations', 10)
            self.declare_parameter('max_correspondence_dist', 0.5)
            self.declare_parameter('huber_sigma', 0.05)
            self.declare_parameter('use_imu_prior', True)
            self.declare_parameter('imu_yaw_weight', 200.0)
            self.declare_parameter('min_vel_cov', 0.02)
            self.declare_parameter('max_vel_cov', 25.0)
            self.declare_parameter('degeneracy_hessian_thresh', 4.0)
            self.declare_parameter('degeneracy_ratio_thresh', 0.05)
            self.declare_parameter('vel_window_size', 4)

            scan_topic = self.get_parameter('scan_topic').value
            imu_topic = self.get_parameter('imu_topic').value
            odom_topic = self.get_parameter('odom_topic').value
            self.odom_frame_id = self.get_parameter('odom_frame_id').value
            self.base_frame_id = self.get_parameter('base_frame_id').value
            self.use_imu_prior = bool(self.get_parameter('use_imu_prior').value)

            self.odom_solver = ScanToScanOdom(
                laser_offset_x=self.get_parameter('laser_offset_x').value,
                laser_offset_y=self.get_parameter('laser_offset_y').value,
                min_range=self.get_parameter('min_range').value,
                max_range=self.get_parameter('max_range').value,
                max_points=self.get_parameter('max_points').value,
                max_iterations=self.get_parameter('max_iterations').value,
                max_correspondence_dist=self.get_parameter('max_correspondence_dist').value,
                huber_sigma=self.get_parameter('huber_sigma').value,
                imu_yaw_weight=self.get_parameter('imu_yaw_weight').value,
                min_vel_cov=self.get_parameter('min_vel_cov').value,
                max_vel_cov=self.get_parameter('max_vel_cov').value,
                degeneracy_hessian_thresh=self.get_parameter('degeneracy_hessian_thresh').value,
                degeneracy_ratio_thresh=self.get_parameter('degeneracy_ratio_thresh').value,
                vel_window_size=self.get_parameter('vel_window_size').value,
            )

            # Integrated SE(2) pose in odom_frame_id (for visualization / diagnostics)
            self._x = 0.0
            self._y = 0.0
            self._yaw = 0.0
            self._last_scan_stamp: Optional[float] = None

            # Ring buffer of (stamp_sec, angular_velocity_z) from IMU
            self._imu_buf: deque = deque(maxlen=200)
            self._latest_wz: Optional[float] = None

            sensor_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
                reliability=ReliabilityPolicy.BEST_EFFORT,
            )
            pub_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE,
            )

            self._odom_pub = self.create_publisher(Odometry, odom_topic, pub_qos)
            self._scan_sub = self.create_subscription(
                LaserScan, scan_topic, self._scan_cb, sensor_qos
            )
            if self.use_imu_prior:
                self._imu_sub = self.create_subscription(
                    Imu, imu_topic, self._imu_cb, sensor_qos
                )

            self.get_logger().info(
                f'LidarOdomNode started: scan={scan_topic}, imu={imu_topic} '
                f'(use_imu={self.use_imu_prior}) -> {odom_topic}'
            )

        def _imu_cb(self, msg: Imu) -> None:
            wz = float(msg.angular_velocity.z)
            if math.isfinite(wz):
                stamp = _stamp_to_sec(msg.header.stamp)
                self._latest_wz = wz
                self._imu_buf.append((stamp, wz))

        def _integrate_imu_dtheta(self, t0: float, t1: float) -> Optional[float]:
            if not self.use_imu_prior or self._latest_wz is None:
                return None
            dt_total = t1 - t0
            if dt_total <= 0.0:
                return None
            # Trapezoidal integration of IMU samples within [t0, t1]
            samples = [(ts, wz) for (ts, wz) in self._imu_buf if t0 <= ts <= t1]
            if len(samples) >= 2:
                dth = 0.0
                for i in range(1, len(samples)):
                    dt_seg = samples[i][0] - samples[i - 1][0]
                    if dt_seg > 0.0:
                        dth += 0.5 * (samples[i][1] + samples[i - 1][1]) * dt_seg
                # Cover boundary gaps if samples don't span full [t0, t1]
                dt_covered = samples[-1][0] - samples[0][0]
                if dt_covered > 0.5 * dt_total:
                    return dth * (dt_total / dt_covered)
            return self._latest_wz * dt_total

        def _scan_cb(self, msg: LaserScan) -> None:
            stamp_sec = _stamp_to_sec(msg.header.stamp)
            if stamp_sec <= 0.0:
                stamp_sec = self.get_clock().now().nanoseconds * 1e-9

            imu_dtheta = None
            if self._last_scan_stamp is not None:
                imu_dtheta = self._integrate_imu_dtheta(self._last_scan_stamp, stamp_sec)

            res = self.odom_solver.update(
                ranges=msg.ranges,
                angle_min=msg.angle_min,
                angle_increment=msg.angle_increment,
                stamp_sec=stamp_sec,
                imu_dtheta=imu_dtheta,
                scan_range_max=msg.range_max,
            )
            if res is not None or self._last_scan_stamp is None:
                self._last_scan_stamp = stamp_sec

            if res is None:
                return

            # Integrate SE(2) pose in odom frame
            c = math.cos(self._yaw)
            s = math.sin(self._yaw)
            self._x += c * res.dx - s * res.dy
            self._y += s * res.dx + c * res.dy
            self._yaw = math.atan2(
                math.sin(self._yaw + res.dtheta), math.cos(self._yaw + res.dtheta)
            )

            odom = Odometry()
            odom.header.stamp = msg.header.stamp
            odom.header.frame_id = self.odom_frame_id
            odom.child_frame_id = self.base_frame_id

            odom.pose.pose.position.x = self._x
            odom.pose.pose.position.y = self._y
            odom.pose.pose.position.z = 0.0
            qx, qy, qz, qw = _yaw_to_quat(self._yaw)
            odom.pose.pose.orientation.x = qx
            odom.pose.pose.orientation.y = qy
            odom.pose.pose.orientation.z = qz
            odom.pose.pose.orientation.w = qw

            # Twist in child_frame_id (base_link)
            odom.twist.twist.linear.x = res.vx
            odom.twist.twist.linear.y = res.vy
            odom.twist.twist.linear.z = 0.0
            odom.twist.twist.angular.x = 0.0
            odom.twist.twist.angular.y = 0.0
            odom.twist.twist.angular.z = res.vyaw

            # 6x6 twist covariance (vx=0, vy=7, vz=14, vroll=21, vpitch=28, vyaw=35)
            twist_cov = [0.0] * 36
            twist_cov[0] = res.cov_vx
            twist_cov[7] = res.cov_vy
            twist_cov[14] = 1e6
            twist_cov[21] = 1e6
            twist_cov[28] = 1e6
            twist_cov[35] = res.cov_vyaw
            odom.twist.covariance = twist_cov

            # Pose covariance intentionally inflated (EKF should fuse twist, not pose)
            pose_cov = [0.0] * 36
            pose_cov[0] = 1.0
            pose_cov[7] = 1.0
            pose_cov[14] = 1e6
            pose_cov[21] = 1e6
            pose_cov[28] = 1e6
            pose_cov[35] = 1.0
            odom.pose.covariance = pose_cov

            self._odom_pub.publish(odom)


def main(args=None) -> None:
    """Entry point for lidar_odom_node."""
    rclpy.init(args=args)
    node = LidarOdomNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
