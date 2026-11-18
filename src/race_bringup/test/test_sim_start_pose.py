import pytest

from race_bringup.sim_start_pose import select_start_pose


@pytest.fixture
def waypoint_document():
    return {
        "global_traj_wpnts_iqp": {
            "wpnts": [{"x_m": 1.0, "y_m": 2.0, "psi_rad": 0.3}]
        },
        "global_traj_wpnts_sp": {
            "wpnts": [{"x_m": 3.0, "y_m": 4.0, "psi_rad": 0.5}]
        },
        "centerline_waypoints": {
            "wpnts": [{"x_m": 5.0, "y_m": 6.0, "psi_rad": 0.7}]
        },
    }


@pytest.mark.parametrize("mode", ["minimum_curvature", "iqp", "raceline"])
def test_start_pose_matches_minimum_curvature_trajectory(waypoint_document, mode):
    assert select_start_pose(waypoint_document, mode) == (1.0, 2.0, 0.3)


@pytest.mark.parametrize("mode", ["shortest_path", "sp"])
def test_start_pose_matches_shortest_path_trajectory(waypoint_document, mode):
    assert select_start_pose(waypoint_document, mode) == (3.0, 4.0, 0.5)


@pytest.mark.parametrize("mode", ["centerline", "center", "centre", "cl"])
def test_start_pose_matches_centerline_trajectory(waypoint_document, mode):
    assert select_start_pose(waypoint_document, mode) == (5.0, 6.0, 0.7)


def test_start_pose_fails_when_selected_trajectory_is_missing():
    with pytest.raises(ValueError, match="global_traj_wpnts_iqp"):
        select_start_pose({}, "minimum_curvature")
