"""Resolve a simulator start pose on the selected global trajectory."""

from __future__ import annotations

from typing import Any


def select_start_pose(waypoint_document: dict[str, Any], trajectory_type: str) -> tuple[float, float, float]:
    """Return x, y, yaw from waypoint zero for the active trajectory type."""
    mode = (trajectory_type or "minimum_curvature").strip().lower()
    if mode in ("shortest_path", "sp"):
        trajectory_key = "global_traj_wpnts_sp"
    elif mode in ("centerline", "center", "centre", "cl"):
        trajectory_key = "centerline_waypoints"
    else:
        trajectory_key = "global_traj_wpnts_iqp"

    waypoints = waypoint_document.get(trajectory_key, {}).get("wpnts", [])
    if not waypoints:
        raise ValueError(f"No waypoints found for trajectory '{mode}' ({trajectory_key})")

    first = waypoints[0]
    return float(first["x_m"]), float(first["y_m"]), float(first["psi_rad"])
