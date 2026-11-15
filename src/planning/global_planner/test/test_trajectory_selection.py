import os
import pathlib
import pytest
import numpy as np
from global_planner.readwrite_global_waypoints import read_global_waypoints, _ensure_centerline_velocity_profile
from f110_msgs.msg import WpntArray, Wpnt


def test_centerline_velocity_profiling():
    """Verify that flat centerline waypoints are automatically profiled with physics limits."""
    # Create synthetic circle track
    wpnts = WpntArray()
    angles = np.linspace(0, 2 * np.pi, 50, endpoint=False)
    r = 2.0
    for i, theta in enumerate(angles):
        w = Wpnt()
        w.id = i
        w.x_m = float(r * np.cos(theta))
        w.y_m = float(r * np.sin(theta))
        w.vx_mps = 2.0  # Flat dummy speed
        wpnts.wpnts.append(w)

    profiled = _ensure_centerline_velocity_profile(wpnts, max_speed=4.0, min_speed=1.0, a_lat_max=4.5)

    speeds = [w.vx_mps for w in profiled.wpnts]
    curvs = [w.kappa_radpm for w in profiled.wpnts]

    assert len(speeds) == 50
    # On a circle of radius 2.0m, curvature kappa ~ 0.5 rad/m
    for k in curvs:
        assert 0.45 <= k <= 0.55
    # Speed should be governed by a_lat_max / kappa = 4.5 / 0.5 = 9.0 -> clamped to max_speed (4.0) or corner limit
    for v in speeds:
        assert 1.0 <= v <= 4.0
    # Cumulative distance s_m must be strictly monotonic
    for i in range(1, len(profiled.wpnts)):
        assert profiled.wpnts[i].s_m > profiled.wpnts[i - 1].s_m


def test_real_map_trajectory_modes():
    """Verify loading real map (iamdone) provides valid IQP, SP, and Centerline trajectories."""
    curr = pathlib.Path(__file__).resolve().parent
    repo_root = curr
    for _ in range(6):
        if (repo_root / 'assets' / 'maps').exists():
            break
        repo_root = repo_root.parent

    iamdone_dir = repo_root / 'assets' / 'maps' / 'iamdone'
    if not (iamdone_dir / 'waypoints' / 'global_waypoints.json').exists():
        pytest.skip("iamdone map waypoints not present in test environment")

    (
        map_info_str, est_lap_time,
        centerline_markers, centerline_waypoints,
        global_traj_markers_iqp, global_traj_wpnts_iqp,
        global_traj_markers_sp, global_traj_wpnts_sp,
        trackbounds_markers
    ) = read_global_waypoints(str(iamdone_dir))

    # 1. Centerline verification
    cl_speeds = [w.vx_mps for w in centerline_waypoints.wpnts]
    assert len(cl_speeds) > 50
    # Must not be all 2.0 flat anymore!
    assert len(set(np.round(cl_speeds, 2))) > 5
    assert min(cl_speeds) >= 1.0
    assert max(cl_speeds) <= 4.5
    assert centerline_waypoints.wpnts[-1].s_m > 15.0

    # 2. IQP & SP verification
    iqp_speeds = [w.vx_mps for w in global_traj_wpnts_iqp.wpnts]
    sp_speeds = [w.vx_mps for w in global_traj_wpnts_sp.wpnts]
    assert len(iqp_speeds) > 50
    assert len(sp_speeds) > 50

    # 3. Markers verification
    assert len(centerline_markers.markers) == len(centerline_waypoints.wpnts)
    assert centerline_markers.markers[0].scale.x > 0.0
    assert centerline_markers.markers[0].color.a == 1.0
