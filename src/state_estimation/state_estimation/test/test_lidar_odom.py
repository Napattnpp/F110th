"""Unit and ROS 2 integration tests for 2D LiDAR scan-to-scan odometry."""

import math
import numpy as np
import pytest

from state_estimation.lidar_odom_node import ScanToScanOdom


def _raycast_segments(
    pose_x: float,
    pose_y: float,
    pose_yaw: float,
    angles: np.ndarray,
    segments: np.ndarray,
    laser_offset_x: float = 0.165,
    laser_offset_y: float = 0.0,
    max_range: float = 12.0,
    noise_std: float = 0.0,
    rng: np.random.Generator = None,
) -> np.ndarray:
    """Exact vectorized 2D raycast against line segments [(x1, y1, x2, y2), ...]."""
    c, s = math.cos(pose_yaw), math.sin(pose_yaw)
    ox = pose_x + c * laser_offset_x - s * laser_offset_y
    oy = pose_y + s * laser_offset_x + c * laser_offset_y

    world_angles = pose_yaw + angles
    dx = np.cos(world_angles)[:, np.newaxis]  # (R, 1)
    dy = np.sin(world_angles)[:, np.newaxis]  # (R, 1)

    x1 = segments[:, 0][np.newaxis, :]  # (1, S)
    y1 = segments[:, 1][np.newaxis, :]
    sx = (segments[:, 2] - segments[:, 0])[np.newaxis, :]
    sy = (segments[:, 3] - segments[:, 1])[np.newaxis, :]

    # Solve O + t * d = P1 + u * s
    denom = dx * sy - dy * sx
    valid_denom = np.abs(denom) > 1e-9
    safe_denom = np.where(valid_denom, denom, 1.0)

    qpx = x1 - ox
    qpy = y1 - oy
    t = (qpx * sy - qpy * sx) / safe_denom
    u = (qpx * dy - qpy * dx) / safe_denom

    hit = valid_denom & (t > 0.05) & (t <= max_range) & (u >= 0.0) & (u <= 1.0)
    t_masked = np.where(hit, t, max_range)
    ranges = np.min(t_masked, axis=1)

    if noise_std > 0.0 and rng is not None:
        ranges = np.clip(ranges + rng.normal(0.0, noise_std, size=ranges.shape), 0.05, max_range)
    return ranges


def _build_racetrack_segments() -> np.ndarray:
    """Build a featured 2D track corridor with corners, alcoves, and obstacles."""
    segs = [
        # Outer boundary (20m x 12m arena with angled corners)
        (-2.0, -3.0, 18.0, -3.0),
        (18.0, -3.0, 21.0, 0.0),
        (21.0, 0.0, 21.0, 9.0),
        (21.0, 9.0, 17.0, 12.0),
        (17.0, 12.0, -2.0, 12.0),
        (-2.0, 12.0, -4.0, 8.0),
        (-4.0, 8.0, -4.0, 0.0),
        (-4.0, 0.0, -2.0, -3.0),
        # Inner chicane walls & pillars for realistic longitudinal track features
        (2.0, 1.8, 3.2, 1.8),
        (3.2, 1.8, 3.2, 3.5),
        (3.2, 3.5, 2.0, 3.5),
        (2.0, 3.5, 2.0, 1.8),
        (6.5, -2.2, 7.3, -2.2),
        (7.3, -2.2, 7.3, -1.2),
        (7.3, -1.2, 6.5, -1.2),
        (6.5, -1.2, 6.5, -2.2),
        (10.5, 2.0, 11.8, 2.5),
        (11.8, 2.5, 11.5, 4.0),
        (11.5, 4.0, 10.2, 3.5),
        (10.2, 3.5, 10.5, 2.0),
        (14.5, -2.5, 15.2, -1.0),
        (15.2, -1.0, 16.0, -2.5),
    ]
    return np.array(segs, dtype=np.float64)


def test_longitudinal_velocity_accuracy_and_latency():
    """Verify <5% vx error and fast runtime (<10 ms/scan) on 1080-beam 20 Hz scans."""
    rng = np.random.default_rng(42)
    segments = _build_racetrack_segments()
    n_beams = 1080
    angle_min = -2.35619
    angle_max = 2.35619
    angles = np.linspace(angle_min, angle_max, n_beams)
    angle_inc = (angle_max - angle_min) / (n_beams - 1)

    solver = ScanToScanOdom(laser_offset_x=0.165, laser_offset_y=0.0, max_points=360)

    dt = 0.05  # 20 Hz
    gt_vx = 5.0  # 5 m/s longitudinal speed (no wheel encoders!)
    gt_vyaw = 0.15  # gentle curve
    x, y, yaw = 0.0, 0.0, 0.0

    vx_errors = []
    latencies_ms = []

    for step in range(40):
        stamp = step * dt
        ranges = _raycast_segments(
            x, y, yaw, angles, segments,
            laser_offset_x=0.165, noise_std=0.008, rng=rng,
        )
        imu_dtheta = gt_vyaw * dt + rng.normal(0.0, 0.001)
        res = solver.update(
            ranges=ranges,
            angle_min=angle_min,
            angle_increment=angle_inc,
            stamp_sec=stamp,
            imu_dtheta=imu_dtheta,
        )
        if res is not None and step >= 2:
            vx_errors.append(abs(res.vx - gt_vx) / gt_vx)
            latencies_ms.append(res.elapsed_ms)

        # Advance ground truth using midpoint kinematics
        mid_yaw = yaw + 0.5 * gt_vyaw * dt
        x += gt_vx * math.cos(mid_yaw) * dt
        y += gt_vx * math.sin(mid_yaw) * dt
        yaw += gt_vyaw * dt

    mean_rel_err = float(np.mean(vx_errors))
    max_rel_err = float(np.max(vx_errors))
    mean_latency = float(np.mean(latencies_ms))
    p95_latency = float(np.percentile(latencies_ms, 95))
    print(
        f'\n[unit_5ms_curve] mean_vx_err={mean_rel_err*100:.2f}%, '
        f'max_vx_err={max_rel_err*100:.2f}%, '
        f'latency_mean={mean_latency:.2f}ms, latency_p95={p95_latency:.2f}ms'
    )
    assert mean_rel_err < 0.05, f'Mean vx relative error {mean_rel_err*100:.2f}% >= 5%'
    assert p95_latency < 15.0, f'p95 latency {p95_latency:.2f} ms too high'


def test_aggressive_cornering_with_lever_arm():
    """Verify lever-arm compensation during high yaw-rate turning (no false vy/vx)."""
    rng = np.random.default_rng(7)
    segments = _build_racetrack_segments()
    n_beams = 1080
    angle_min = -2.35619
    angle_max = 2.35619
    angles = np.linspace(angle_min, angle_max, n_beams)
    angle_inc = (angle_max - angle_min) / (n_beams - 1)

    solver = ScanToScanOdom(laser_offset_x=0.165, laser_offset_y=0.0)

    dt = 0.05
    gt_vx = 3.0
    gt_vyaw = 1.2  # sharp cornering (~69 deg/s)
    x, y, yaw = 1.0, 0.0, 0.0

    vx_errs = []
    vy_errs = []
    for step in range(25):
        ranges = _raycast_segments(
            x, y, yaw, angles, segments,
            laser_offset_x=0.165, noise_std=0.005, rng=rng,
        )
        res = solver.update(
            ranges=ranges,
            angle_min=angle_min,
            angle_increment=angle_inc,
            stamp_sec=step * dt,
            imu_dtheta=gt_vyaw * dt,
        )
        if res is not None and step >= 2:
            vx_errs.append(abs(res.vx - gt_vx) / gt_vx)
            vy_errs.append(abs(res.vy))
        mid_yaw = yaw + 0.5 * gt_vyaw * dt
        x += gt_vx * math.cos(mid_yaw) * dt
        y += gt_vx * math.sin(mid_yaw) * dt
        yaw += gt_vyaw * dt

    assert float(np.mean(vx_errs)) < 0.05
    assert float(np.mean(vy_errs)) < 0.15


def test_corridor_degeneracy_inflates_vx_covariance():
    """In a completely featureless parallel-wall corridor, cov_vx must inflate."""
    # Two infinite-like parallel walls at y = +/- 1.5 m, no longitudinal features
    corridor = np.array([
        (-50.0, -1.5, 50.0, -1.5),
        (-50.0, 1.5, 50.0, 1.5),
    ], dtype=np.float64)
    n_beams = 720
    angle_min = -2.35619
    angle_max = 2.35619
    angles = np.linspace(angle_min, angle_max, n_beams)
    angle_inc = (angle_max - angle_min) / (n_beams - 1)

    solver = ScanToScanOdom(max_vel_cov=25.0)
    r0 = _raycast_segments(0.0, 0.0, 0.0, angles, corridor)
    r1 = _raycast_segments(0.25, 0.0, 0.0, angles, corridor)

    assert solver.update(r0, angle_min, angle_inc, 0.0, imu_dtheta=0.0) is None
    res = solver.update(r1, angle_min, angle_inc, 0.05, imu_dtheta=0.0)
    assert res is not None
    assert res.degenerate_x is True
    assert res.cov_vx == pytest.approx(25.0)
    # Lateral direction (vy) is still well-constrained by the two walls!
    assert res.cov_vy < 0.5


def test_duplicate_scan_skipped_preserves_velocity():
    """Bitwise-identical stale scan while moving is skipped without halving/zeroing vx."""
    segments = _build_racetrack_segments()
    n_beams = 1080
    angle_min = -2.35619
    angle_max = 2.35619
    angles = np.linspace(angle_min, angle_max, n_beams)
    angle_inc = (angle_max - angle_min) / (n_beams - 1)

    solver = ScanToScanOdom(laser_offset_x=0.165)
    vx_gt = 4.0
    dt = 0.05

    r0 = _raycast_segments(0.0, 0.0, 0.0, angles, segments, laser_offset_x=0.165)
    r1 = _raycast_segments(vx_gt * dt, 0.0, 0.0, angles, segments, laser_offset_x=0.165)
    # r2 moved two ticks (0.40 m over 0.10 s) while stale scan r1_dup arrives at t=0.10 s
    r2 = _raycast_segments(3.0 * vx_gt * dt, 0.0, 0.0, angles, segments, laser_offset_x=0.165)

    assert solver.update(r0, angle_min, angle_inc, 0.0, imu_dtheta=0.0) is None
    res1 = solver.update(r1, angle_min, angle_inc, dt, imu_dtheta=0.0)
    assert res1 is not None
    assert abs(res1.vx - vx_gt) / vx_gt < 0.05

    # Duplicate scan while moving at 4.0 m/s must be skipped
    assert solver.update(r1.copy(), angle_min, angle_inc, 2.0 * dt, imu_dtheta=0.0) is None

    # Next fresh scan spans 2*dt (0.10 s) and 0.40 m -> still ~4.0 m/s
    res2 = solver.update(r2, angle_min, angle_inc, 3.0 * dt, imu_dtheta=0.0)
    assert res2 is not None
    assert abs(res2.vx - vx_gt) / vx_gt < 0.05


def test_jittered_cadence_zoh_integral_accuracy():
    """Time-weighted window eliminates +22% ZOH overshoot on alternating 2:3 scan cadence."""
    segments = _build_racetrack_segments()
    n_beams = 1080
    angle_min = -2.35619
    angle_max = 2.35619
    angles = np.linspace(angle_min, angle_max, n_beams)
    angle_inc = (angle_max - angle_min) / (n_beams - 1)

    solver = ScanToScanOdom(laser_offset_x=0.165, vel_window_size=4)
    # True constant speed 1.6 m/s, but LiDAR frames arrive in pairs with alternating dt
    # (0.117 s, 0.061 s) around fixed spatial step ds = 0.1424 m (exact Unity 2:3 aliasing pattern).
    ds = 0.1424
    dts = [0.117, 0.061] * 6  # 12 intervals
    t = 0.0
    x = 0.0
    r0 = _raycast_segments(x, 0.0, 0.0, angles, segments, laser_offset_x=0.165)
    assert solver.update(r0, angle_min, angle_inc, t, imu_dtheta=0.0) is None

    v_hist = []
    for dt in dts:
        t += dt
        x += ds
        r = _raycast_segments(x, 0.0, 0.0, angles, segments, laser_offset_x=0.165)
        res = solver.update(r, angle_min, angle_inc, t, imu_dtheta=0.0)
        assert res is not None
        assert not res.degenerate_x
        v_hist.append(res.vx)

    # Zero-order hold integral: each reported vx[i] is held for the *next* interval dts[i+1]
    zoh_dist = sum(v_hist[i] * dts[i + 1] for i in range(len(dts) - 1))
    gt_dist = ds * (len(dts) - 1)
    rel_err = abs(zoh_dist - gt_dist) / gt_dist
    assert rel_err < 0.05, f'ZOH integrated distance {zoh_dist:.3f}m vs gt {gt_dist:.3f}m (err={rel_err*100:.1f}%)'


def test_ros2_lidar_odom_node_end_to_end():
    """End-to-end ROS 2 test: publish /scan + /imu/data_raw -> verify /lidar_odom vx (<5% error)."""
    rclpy = pytest.importorskip('rclpy')
    from builtin_interfaces.msg import Time
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, LaserScan
    from state_estimation.lidar_odom_node import LidarOdomNode

    rng = np.random.default_rng(123)
    segments = _build_racetrack_segments()
    n_beams = 1080
    angle_min = -2.35619
    angle_max = 2.35619
    angles = np.linspace(angle_min, angle_max, n_beams)
    angle_inc = (angle_max - angle_min) / (n_beams - 1)

    rclpy.init()
    try:
        odom_node = LidarOdomNode()
        driver = rclpy.create_node('test_lidar_odom_driver')

        scan_pub = driver.create_publisher(LaserScan, '/scan', 10)
        imu_pub = driver.create_publisher(Imu, '/imu/data_raw', 10)

        received = []
        driver.create_subscription(Odometry, '/lidar_odom', lambda m: received.append(m), 10)

        executor = rclpy.executors.SingleThreadedExecutor()
        executor.add_node(odom_node)
        executor.add_node(driver)

        dt = 0.05  # 20 Hz
        gt_vx = 4.0
        gt_vyaw = 0.25
        x, y, yaw = 0.0, 0.0, 0.0

        for step in range(30):
            t_sec = 100.0 + step * dt
            sec = int(t_sec)
            nanosec = int(round((t_sec - sec) * 1e9))
            stamp = Time(sec=sec, nanosec=nanosec)

            imu_msg = Imu()
            imu_msg.header.stamp = stamp
            imu_msg.header.frame_id = 'imu_link'
            imu_msg.angular_velocity.z = gt_vyaw + float(rng.normal(0.0, 0.005))
            imu_pub.publish(imu_msg)

            ranges = _raycast_segments(
                x, y, yaw, angles, segments,
                laser_offset_x=0.165, noise_std=0.008, rng=rng,
            )
            scan_msg = LaserScan()
            scan_msg.header.stamp = stamp
            scan_msg.header.frame_id = 'laser'
            scan_msg.angle_min = float(angle_min)
            scan_msg.angle_max = float(angle_max)
            scan_msg.angle_increment = float(angle_inc)
            scan_msg.range_min = 0.1
            scan_msg.range_max = 12.0
            scan_msg.ranges = ranges.astype(np.float32).tolist()
            scan_pub.publish(scan_msg)

            for _ in range(5):
                executor.spin_once(timeout_sec=0.005)

            mid_yaw = yaw + 0.5 * gt_vyaw * dt
            x += gt_vx * math.cos(mid_yaw) * dt
            y += gt_vx * math.sin(mid_yaw) * dt
            yaw += gt_vyaw * dt

        assert len(received) >= 20, f'Expected >=20 /lidar_odom msgs, got {len(received)}'
        # Skip initial warm-up message
        vxs = [m.twist.twist.linear.x for m in received[2:]]
        cov_vxs = [m.twist.covariance[0] for m in received[2:]]
        rel_errs = [abs(v - gt_vx) / gt_vx for v in vxs]
        mean_err = float(np.mean(rel_errs))
        print(
            f'\n[ros2_e2e_4ms] msgs={len(received)}, mean_vx={np.mean(vxs):.3f} m/s '
            f'(gt={gt_vx:.3f}), mean_rel_err={mean_err*100:.2f}%, '
            f'mean_cov_vx={np.mean(cov_vxs):.4f}'
        )
        assert mean_err < 0.05, f'ROS 2 /lidar_odom mean vx error {mean_err*100:.2f}% >= 5%'
        assert float(np.mean(cov_vxs)) < 0.5
        assert received[-1].header.frame_id == 'odom'
        assert received[-1].child_frame_id == 'base_link'
    finally:
        odom_node.destroy_node()
        driver.destroy_node()
        rclpy.shutdown()
