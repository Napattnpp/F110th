#!/usr/bin/env python3
"""4-Bucket Environment & Fault-Isolation Diagnostic CLI (`make check_map`).

Classifies a live ROS 2 run or recorded rosbag2 into one of four buckets:
  - MAP_DRIFT (exit 2): localized wall shift vs. static .pgm map
  - AMCL_JUMP (exit 2): global map-residual spike or map-vs-odom pose jump
  - LOW_GRIP  (exit 0, WARN): map & localization clean, severe understeer
  - CLEAN_ENV (exit 0, PASS): map, localization, and grip nominal
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
import time
from collections import defaultdict
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt
from scipy.spatial import cKDTree

REPO_ROOT = Path(__file__).resolve().parents[1]


def _quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _resolve_map_yaml(map_arg: str) -> Tuple[Path, str]:
    p = Path(map_arg)
    if p.is_file():
        return p.resolve(), p.stem
    name = map_arg
    candidates = [
        REPO_ROOT / "assets" / "maps" / name / "clean" / f"{name}.yaml",
        REPO_ROOT / "assets" / "maps" / name / f"{name}.yaml",
        REPO_ROOT / "assets" / "maps" / name / "raw" / f"{name}.yaml",
        REPO_ROOT / "src" / "race_bringup" / "maps" / f"{name}.yaml",
    ]
    for c in candidates:
        if c.is_file():
            return c.resolve(), name
    raise FileNotFoundError(f"Could not locate map YAML for '{map_arg}' (tried {[str(c) for c in candidates]})")


def _load_static_map(yaml_path: Path) -> Tuple[np.ndarray, np.ndarray, np.ndarray, float, Tuple[float, float]]:
    with open(yaml_path, "r") as f:
        meta = yaml.safe_load(f)
    img_path = (yaml_path.parent / meta["image"]).resolve()
    img = np.asarray(Image.open(img_path).convert("L"), dtype=np.uint8)
    # Flip vertically so row 0 corresponds to world origin_y (ROS map convention)
    img_ros = np.flipud(img)
    occupied = img_ros <= 128
    resolution = float(meta["resolution"])
    ox, oy = float(meta["origin"][0]), float(meta["origin"][1])
    dist_edt = distance_transform_edt(~occupied) * resolution
    return img_ros, occupied, dist_edt, resolution, (ox, oy)


def _raycast_wall_dist(
    x: float, y: float, nx: float, ny: float, occupied: np.ndarray, origin: Tuple[float, float], res: float, max_d: float = 4.0
) -> float:
    h, w = occupied.shape
    ox, oy = origin
    step = 0.5 * res
    d = step
    while d <= max_d:
        px = int(round((x + d * nx - ox) / res))
        py = int(round((y + d * ny - oy) / res))
        if px < 0 or px >= w or py < 0 or py >= h or occupied[py, px]:
            return d
        d += step
    return max_d


def _load_waypoints(
    yaml_path: Path, map_name: str, occupied: np.ndarray, origin: Tuple[float, float], res: float
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, float]:
    map_root = yaml_path.parent.parent if yaml_path.parent.name in ("clean", "raw") else yaml_path.parent
    wp_dir = map_root / "waypoints"
    json_path = wp_dir / "global_waypoints.json"
    if not json_path.is_file():
        json_path = REPO_ROOT / "assets" / "maps" / map_name / "waypoints" / "global_waypoints.json"

    if json_path.is_file():
        with open(json_path, "r") as f:
            data = json.load(f)
        wpnts = None
        for key in ("centerline_waypoints", "global_traj_wpnts_iqp", "global_traj_wpnts_sp"):
            if key in data and data[key].get("wpnts"):
                wpnts = data[key]["wpnts"]
                break
        if wpnts:
            wx = np.array([w["x_m"] for w in wpnts], dtype=np.float64)
            wy = np.array([w["y_m"] for w in wpnts], dtype=np.float64)
            wpsi = np.array([w["psi_rad"] for w in wpnts], dtype=np.float64)
            ws = np.array([w["s_m"] for w in wpnts], dtype=np.float64)
            wdl = np.array([w.get("d_left", 0.0) for w in wpnts], dtype=np.float64)
            wdr = np.array([w.get("d_right", 0.0) for w in wpnts], dtype=np.float64)
            ds_close = math.hypot(wx[0] - wx[-1], wy[0] - wy[-1])
            track_len = float(ws[-1] + ds_close)
            if np.all(wdl <= 0.05) or np.all(wdr <= 0.05):
                wdl = np.array([_raycast_wall_dist(wx[i], wy[i], -math.sin(wpsi[i]), math.cos(wpsi[i]), occupied, origin, res) for i in range(len(wx))])
                wdr = np.array([_raycast_wall_dist(wx[i], wy[i], math.sin(wpsi[i]), -math.cos(wpsi[i]), occupied, origin, res) for i in range(len(wx))])
            return wx, wy, wpsi, ws, wdl, wdr, track_len

    # Fallback: CSV raceline or centerline
    csv_candidates = [
        wp_dir / f"{map_name}_centerline.csv",
        wp_dir / f"{map_name}_raceline.csv",
        REPO_ROOT / "assets" / "maps" / map_name / "waypoints" / f"{map_name}_centerline.csv",
    ]
    for cp in csv_candidates:
        if not cp.is_file():
            continue
        rows = []
        with open(cp, "r") as f:
            lines = [ln.strip() for ln in f if ln.strip() and not ln.strip().startswith("#") and not ln.strip().startswith('"#')]
        delim = ";" if (";" in lines[0]) else ","
        reader = csv.DictReader(lines, delimiter=delim)
        for r in reader:
            rows.append(r)
        if not rows:
            continue
        wx = np.array([float(r["x_m"]) for r in rows], dtype=np.float64)
        wy = np.array([float(r["y_m"]) for r in rows], dtype=np.float64)
        dx = np.roll(wx, -1) - wx
        dy = np.roll(wy, -1) - wy
        wpsi = np.array([float(r["psi_rad"]) for r in rows], dtype=np.float64) if "psi_rad" in rows[0] else np.arctan2(dy, dx)
        ds = np.hypot(dx, dy)
        ws = np.concatenate([[0.0], np.cumsum(ds[:-1])])
        track_len = float(np.sum(ds))
        if "d_left" in rows[0] and "d_right" in rows[0]:
            wdl = np.array([float(r["d_left"]) for r in rows], dtype=np.float64)
            wdr = np.array([float(r["d_right"]) for r in rows], dtype=np.float64)
        else:
            wdl = np.array([_raycast_wall_dist(wx[i], wy[i], -math.sin(wpsi[i]), math.cos(wpsi[i]), occupied, origin, res) for i in range(len(wx))])
            wdr = np.array([_raycast_wall_dist(wx[i], wy[i], math.sin(wpsi[i]), -math.cos(wpsi[i]), occupied, origin, res) for i in range(len(wx))])
        return wx, wy, wpsi, ws, wdl, wdr, track_len

    raise FileNotFoundError(f"No global_waypoints.json or centerline/raceline CSV found for '{map_name}'")


def _load_bag_data(bag_dir: str) -> Dict[str, object]:
    import rosbag2_py
    import yaml
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    bag_path = Path(bag_dir)
    info: Dict[str, object] = {}
    meta_path = bag_path / "metadata.yaml"
    if meta_path.exists():
        with open(meta_path, "r", encoding="utf-8") as mf:
            meta = yaml.safe_load(mf) or {}
        info = meta.get("rosbag2_bagfile_information") or {}
    storage_id = str(
        info.get("storage_identifier")
        or ("mcap" if any(bag_path.glob("*.mcap*")) else "sqlite3")
    )
    is_compressed = bool(info.get("compression_format")) or any(bag_path.glob("*.zstd"))
    reader = (
        rosbag2_py.SequentialCompressionReader()
        if is_compressed
        else rosbag2_py.SequentialReader()
    )
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_path), storage_id=storage_id),
        rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = {
        "/scan", "/car_state/odom", "/amcl_pose", "/ego_racecar/odom", "/odom",
        "/drive", "/vesc/high_level/ackermann_cmd_mux/input/nav_1", "/imu/data_raw", "/imu/data",
    }
    msg_cls = {t: get_message(tp) for t, tp in topic_types.items() if t in wanted}

    raw: Dict[str, List[Tuple[float, object]]] = defaultdict(list)
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        cls = msg_cls.get(topic)
        if cls is None:
            continue
        msg = deserialize_message(data, cls)
        hdr = getattr(msg, "header", None)
        if hdr is not None and (hdr.stamp.sec > 0 or hdr.stamp.nanosec > 0):
            t_s = float(hdr.stamp.sec) + float(hdr.stamp.nanosec) * 1e-9
        else:
            t_s = float(t_ns) * 1e-9
        raw[topic].append((t_s, msg))
    return _pack_streams(raw)


def _record_live_data(duration_s: float) -> Dict[str, object]:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from ackermann_msgs.msg import AckermannDriveStamped
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, LaserScan

    rclpy.init()
    node = Node("diagnose_map_drift_live")
    raw: Dict[str, List[Tuple[float, object]]] = defaultdict(list)
    qos_be = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=20)
    qos_rel = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=20)

    def _cb(topic_name: str):
        def _inner(msg):
            hdr = getattr(msg, "header", None)
            if hdr is not None and (hdr.stamp.sec > 0 or hdr.stamp.nanosec > 0):
                t_s = float(hdr.stamp.sec) + float(hdr.stamp.nanosec) * 1e-9
            else:
                t_s = node.get_clock().now().nanoseconds * 1e-9
            raw[topic_name].append((t_s, msg))
        return _inner

    subs = [
        node.create_subscription(LaserScan, "/scan", _cb("/scan"), qos_be),
        node.create_subscription(Odometry, "/car_state/odom", _cb("/car_state/odom"), qos_rel),
        node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", _cb("/amcl_pose"), qos_rel),
        node.create_subscription(Odometry, "/ego_racecar/odom", _cb("/ego_racecar/odom"), qos_rel),
        node.create_subscription(Odometry, "/odom", _cb("/odom"), qos_rel),
        node.create_subscription(AckermannDriveStamped, "/drive", _cb("/drive"), qos_rel),
        node.create_subscription(Imu, "/imu/data_raw", _cb("/imu/data_raw"), qos_be),
        node.create_subscription(Imu, "/imu/data", _cb("/imu/data"), qos_be),
    ]
    t_end = time.monotonic() + max(1.0, float(duration_s))
    try:
        while time.monotonic() < t_end and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        for s in subs:
            node.destroy_subscription(s)
        node.destroy_node()
        rclpy.shutdown()
    return _pack_streams(raw)


def _pack_streams(raw: Dict[str, List[Tuple[float, object]]]) -> Dict[str, object]:
    scans = [
        (t, float(m.angle_min), float(m.angle_increment), np.asarray(m.ranges, dtype=np.float64))
        for t, m in sorted(raw.get("/scan", []), key=lambda x: x[0])
    ]

    map_topic, map_msgs = None, []
    for cand in ("/car_state/odom", "/amcl_pose", "/ego_racecar/odom"):
        if raw.get(cand):
            map_topic = cand
            map_msgs = sorted(raw[cand], key=lambda x: x[0])
            break

    def _extract_poses(msgs, is_amcl: bool):
        if not msgs:
            return None
        ts = np.array([t for t, _ in msgs], dtype=np.float64)
        xs, ys, yaws, vxs, oms = [], [], [], [], []
        for _, m in msgs:
            p = m.pose.pose.position
            q = m.pose.pose.orientation
            xs.append(float(p.x))
            ys.append(float(p.y))
            yaws.append(_quat_to_yaw(q))
            if is_amcl:
                vxs.append(np.nan)
                oms.append(np.nan)
            else:
                vxs.append(float(m.twist.twist.linear.x))
                oms.append(float(m.twist.twist.angular.z))
        return {
            "t": ts, "x": np.asarray(xs), "y": np.asarray(ys),
            "yaw": np.unwrap(np.asarray(yaws)), "vx": np.asarray(vxs), "omega": np.asarray(oms),
        }

    map_poses = _extract_poses(map_msgs, is_amcl=(map_topic == "/amcl_pose"))
    odom_topic, odom_msgs = None, []
    for cand in ("/ego_racecar/odom", "/odom"):
        if raw.get(cand) and cand != map_topic:
            odom_topic = cand
            odom_msgs = sorted(raw[cand], key=lambda x: x[0])
            break
    odom_poses = _extract_poses(odom_msgs, is_amcl=False)

    drive_msgs = sorted(raw.get("/drive") or raw.get("/vesc/high_level/ackermann_cmd_mux/input/nav_1") or [], key=lambda x: x[0])
    drives = None
    if drive_msgs:
        drives = {
            "t": np.array([t for t, _ in drive_msgs], dtype=np.float64),
            "speed": np.array([float(m.drive.speed) for _, m in drive_msgs], dtype=np.float64),
            "steer": np.array([float(m.drive.steering_angle) for _, m in drive_msgs], dtype=np.float64),
        }

    imu_msgs = sorted(raw.get("/imu/data_raw") or raw.get("/imu/data") or [], key=lambda x: x[0])
    imu = None
    if imu_msgs:
        imu = {
            "t": np.array([t for t, _ in imu_msgs], dtype=np.float64),
            "omega": np.array([float(m.angular_velocity.z) for _, m in imu_msgs], dtype=np.float64),
        }

    return {
        "scans": scans, "map_topic": map_topic, "map_poses": map_poses,
        "odom_topic": odom_topic, "odom_poses": odom_poses, "drives": drives, "imu": imu,
    }


def _merge_sector_ranges(drifted: List[Dict[str, object]]) -> List[Dict[str, object]]:
    by_side: Dict[str, List[Dict[str, object]]] = defaultdict(list)
    for item in drifted:
        by_side[str(item["side"])].append(item)
    merged = []
    for side, items in by_side.items():
        items.sort(key=lambda d: int(d["s_bin"]))
        cur = None
        for it in items:
            sb = int(it["s_bin"])
            if cur is None or sb > cur["s_end"] + 1:
                if cur is not None:
                    merged.append(cur)
                cur = {
                    "side": side, "s_start": sb, "s_end": sb + 1,
                    "frames": int(it["frames"]),
                    "p75_res_m": [float(it["p75_residual_m"])],
                    "inward_cm": [float(it["median_inward_shift_cm"])],
                }
            else:
                cur["s_end"] = sb + 1
                cur["frames"] = max(cur["frames"], int(it["frames"]))
                cur["p75_res_m"].append(float(it["p75_residual_m"]))
                cur["inward_cm"].append(float(it["median_inward_shift_cm"]))
        if cur is not None:
            merged.append(cur)
    out = []
    for m in merged:
        out.append({
            "side": m["side"],
            "s_start_m": m["s_start"],
            "s_end_m": m["s_end"],
            "frames": m["frames"],
            "max_p75_residual_m": round(max(m["p75_res_m"]), 3),
            "median_inward_shift_cm": round(float(np.median(m["inward_cm"])), 1),
        })
    out.sort(key=lambda d: (d["s_start_m"], d["side"]))
    return out


def analyze_environment(
    streams: Dict[str, object],
    dist_edt: np.ndarray,
    resolution: float,
    origin: Tuple[float, float],
    waypoints: Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, float],
    laser_x: float = 0.275,
    wheelbase: float = 0.300,
) -> Tuple[Dict[str, object], np.ndarray, np.ndarray, np.ndarray]:
    wx_wp, wy_wp, wpsi_wp, ws_wp, wdl_wp, wdr_wp, track_len = waypoints
    tree = cKDTree(np.column_stack([wx_wp, wy_wp]))
    n_s_bins = max(1, int(math.ceil(track_len)))
    h, w = dist_edt.shape
    ox, oy = origin

    scans = streams["scans"]
    mp = streams["map_poses"]
    if not scans or mp is None or len(mp["t"]) < 2:
        raise RuntimeError("Insufficient /scan or map-frame pose messages to diagnose environment.")

    t_mp = mp["t"]
    sector_frame_p75: Dict[Tuple[int, str], List[float]] = defaultdict(list)
    sector_frame_med: Dict[Tuple[int, str], List[float]] = defaultdict(list)
    sector_frame_inward: Dict[Tuple[int, str], List[float]] = defaultdict(list)
    frame_global_meds: List[float] = []
    plot_x, plot_y, plot_r = [], [], []

    for t_s, a_min, a_inc, ranges in scans:
        if t_s < t_mp[0] - 0.15 or t_s > t_mp[-1] + 0.15:
            continue
        cx = float(np.interp(t_s, t_mp, mp["x"]))
        cy = float(np.interp(t_s, t_mp, mp["y"]))
        cyaw = float(np.interp(t_s, t_mp, mp["yaw"]))

        angles = a_min + np.arange(len(ranges), dtype=np.float64) * a_inc
        valid = np.isfinite(ranges) & (ranges > 0.15) & (ranges < 12.0)
        if not np.any(valid):
            continue
        rv = ranges[valid]
        av = angles[valid]
        bx = rv * np.cos(av) + laser_x
        by = rv * np.sin(av)
        chassis = (bx >= -0.25) & (bx <= 0.08) & (np.abs(by) <= 0.18)
        bx, by = bx[~chassis], by[~chassis]
        if len(bx) == 0:
            continue

        c, s = math.cos(cyaw), math.sin(cyaw)
        hx = cx + bx * c - by * s
        hy = cy + bx * s + by * c
        ix = np.rint((hx - ox) / resolution).astype(np.int64)
        iy = np.rint((hy - oy) / resolution).astype(np.int64)
        inb = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
        if not np.any(inb):
            continue
        hx, hy, ix, iy = hx[inb], hy[inb], ix[inb], iy[inb]
        res_m = dist_edt[iy, ix]
        frame_global_meds.append(float(np.median(res_m)))

        # Subsample points for plotting (<= 100 pts/frame)
        stride = max(1, len(hx) // 100)
        plot_x.append(hx[::stride])
        plot_y.append(hy[::stride])
        plot_r.append(res_m[::stride])

        _, nn = tree.query(np.column_stack([hx, hy]))
        dx = hx - wx_wp[nn]
        dy = hy - wy_wp[nn]
        psi_n = wpsi_wp[nn]
        d_lat = -dx * np.sin(psi_n) + dy * np.cos(psi_n)
        s_bins = np.floor(ws_wp[nn]).astype(np.int64) % n_s_bins
        is_left = d_lat > 0.0
        bounds = np.where(is_left, wdl_wp[nn], wdr_wp[nn])
        inward = np.maximum(0.0, bounds - np.abs(d_lat))

        # Per-frame sector stats so one noisy frame cannot dominate
        frame_bins: Dict[Tuple[int, str], List[Tuple[float, float]]] = defaultdict(list)
        for k in range(len(res_m)):
            key = (int(s_bins[k]), "LEFT" if is_left[k] else "RIGHT")
            frame_bins[key].append((float(res_m[k]), float(inward[k])))
        for key, pairs in frame_bins.items():
            if len(pairs) < 2:
                continue
            r_arr = [p[0] for p in pairs]
            in_arr = [p[1] for p in pairs]
            sector_frame_p75[key].append(float(np.percentile(r_arr, 75)))
            sector_frame_med[key].append(float(np.median(r_arr)))
            sector_frame_inward[key].append(float(np.median(in_arr)))

    global_med = float(np.median(frame_global_meds)) if frame_global_meds else 0.0

    # AMCL jump detection: compare map-frame displacement vs odom displacement
    amcl_jumps = 0
    max_jump_m = 0.0
    op = streams["odom_poses"]
    if op is not None and len(op["t"]) >= 2:
        t_op = op["t"]
        for i in range(1, len(t_mp)):
            dt = t_mp[i] - t_mp[i - 1]
            if dt <= 0.0 or dt > 0.25 or t_mp[i - 1] < t_op[0] or t_mp[i] > t_op[-1]:
                continue
            dmx = mp["x"][i] - mp["x"][i - 1]
            dmy = mp["y"][i] - mp["y"][i - 1]
            dm = math.hypot(dmx, dmy)
            ox0, oy0 = float(np.interp(t_mp[i - 1], t_op, op["x"])), float(np.interp(t_mp[i - 1], t_op, op["y"]))
            ox1, oy1 = float(np.interp(t_mp[i], t_op, op["x"])), float(np.interp(t_mp[i], t_op, op["y"]))
            dox, doy = ox1 - ox0, oy1 - oy0
            do = math.hypot(dox, doy)
            if dm > 2.0 or do > 2.0:
                continue  # ignore sim teleports
            dyaw = mp["yaw"][i - 1] - float(np.interp(t_mp[i - 1], t_op, op["yaw"]))
            rx = dox * math.cos(dyaw) - doy * math.sin(dyaw)
            ry = dox * math.sin(dyaw) + doy * math.cos(dyaw)
            jump_err = math.hypot(dmx - rx, dmy - ry)
            if jump_err > max_jump_m:
                max_jump_m = jump_err
            if jump_err > 0.15:
                amcl_jumps += 1

    # Sector drift evaluation
    visited_sectors = 0
    clean_sectors = 0
    drifted_raw: List[Dict[str, object]] = []
    for key, p75_list in sector_frame_p75.items():
        n_fr = len(p75_list)
        if n_fr < 5:
            continue
        visited_sectors += 1
        med_r = float(np.median(sector_frame_med[key]))
        if med_r <= 0.10:
            clean_sectors += 1
        if n_fr >= 15:
            sec_p75 = float(np.median(p75_list))
            sec_inward = float(np.median(sector_frame_inward[key]))
            if sec_p75 > 0.15 and sec_inward > 0.12:
                drifted_raw.append({
                    "s_bin": key[0], "side": key[1], "frames": n_fr,
                    "p75_residual_m": round(sec_p75, 4),
                    "median_inward_shift_cm": round(sec_inward * 100.0, 1),
                })

    clean_frac = (clean_sectors / visited_sectors) if visited_sectors > 0 else 1.0
    drifted_ranges = _merge_sector_ranges(drifted_raw)

    # Low-grip check
    grip_ratio = None
    grip_samples = 0
    drives = streams["drives"]
    if drives is not None and len(drives["t"]) >= 10:
        vx_src = op if (op is not None and not np.all(np.isnan(op["vx"]))) else mp
        om_src = streams["imu"] if streams["imu"] is not None else vx_src
        if not np.all(np.isnan(vx_src["vx"])) and not np.all(np.isnan(om_src["omega"])):
            v_d = np.interp(drives["t"], vx_src["t"], vx_src["vx"])
            om_d = np.interp(drives["t"], om_src["t"], om_src["omega"])
            st = drives["steer"]
            mask = (v_d > 1.5) & (np.abs(st) > 0.08)
            grip_samples = int(np.sum(mask))
            if grip_samples >= 10:
                om_kin = v_d[mask] * np.tan(st[mask]) / wheelbase
                valid_k = np.abs(om_kin) > 0.15
                if np.sum(valid_k) >= 10:
                    grip_ratio = float(np.median(np.abs(om_d[mask][valid_k]) / np.abs(om_kin[valid_k])))

    # 4-Bucket Verdict
    note = ""
    if global_med > 0.15 or amcl_jumps > 0:
        verdict, status, exit_code = "AMCL_JUMP", "FAIL", 2
    elif len(drifted_ranges) >= 1 and clean_frac >= 0.50:
        verdict, status, exit_code = "MAP_DRIFT", "FAIL", 2
    elif grip_ratio is not None and grip_ratio < 0.78:
        verdict, status, exit_code = "LOW_GRIP", "WARN", 0
    else:
        verdict, exit_code = "CLEAN_ENV", 0
        if global_med > 0.08:
            status = "WARN"
            note = f"Global median residual {global_med:.3f}m in (0.08, 0.15]m with no localized drifted sectors"
        else:
            status = "PASS"

    summary = {
        "verdict": verdict,
        "status": status,
        "exit_code": exit_code,
        "scan_frames_analyzed": len(frame_global_meds),
        "map_pose_topic": streams["map_topic"],
        "odom_topic": streams["odom_topic"],
        "global_median_residual_m": round(global_med, 4),
        "amcl_jump_count": amcl_jumps,
        "max_pose_jump_m": round(max_jump_m, 4),
        "visited_sectors": visited_sectors,
        "clean_sector_fraction": round(clean_frac, 3),
        "drifted_sectors": drifted_ranges,
        "grip_cornering_samples": grip_samples,
        "grip_yaw_ratio_median": round(grip_ratio, 3) if grip_ratio is not None else None,
        "note": note,
    }
    px_all = np.concatenate(plot_x) if plot_x else np.empty(0)
    py_all = np.concatenate(plot_y) if plot_y else np.empty(0)
    pr_all = np.concatenate(plot_r) if plot_r else np.empty(0)
    return summary, px_all, py_all, pr_all


def _save_overlay_png(
    out_png: Path,
    img_ros: np.ndarray,
    resolution: float,
    origin: Tuple[float, float],
    waypoints: Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, float],
    px: np.ndarray,
    py: np.ndarray,
    pr: np.ndarray,
    summary: Dict[str, object],
) -> None:
    out_png.parent.mkdir(parents=True, exist_ok=True)
    h, w = img_ros.shape
    ox, oy = origin
    extent = [ox, ox + w * resolution, oy, oy + h * resolution]

    fig, ax = plt.subplots(figsize=(10, 8), dpi=140)
    ax.imshow(img_ros, cmap="gray", origin="lower", extent=extent, alpha=0.85)
    ax.plot(waypoints[0], waypoints[1], color="cyan", linewidth=1.2, label="Global trajectory")

    if len(px) > 0:
        if len(px) > 30000:
            step = len(px) // 30000
            px, py, pr = px[::step], py[::step], pr[::step]
        g = pr <= 0.10
        y = (pr > 0.10) & (pr <= 0.15)
        r = pr > 0.15
        if np.any(g):
            ax.scatter(px[g], py[g], s=1.2, c="#22c55e", alpha=0.5, label="<= 0.10 m")
        if np.any(y):
            ax.scatter(px[y], py[y], s=2.2, c="#eab308", alpha=0.75, label="0.10-0.15 m")
        if np.any(r):
            ax.scatter(px[r], py[r], s=3.5, c="#ef4444", alpha=0.9, label="> 0.15 m")

    title = (
        f"Map Check Verdict: {summary['verdict']} ({summary['status']}) | "
        f"med_res={summary['global_median_residual_m']:.3f}m | jumps={summary['amcl_jump_count']}"
    )
    ax.set_title(title, fontsize=11, fontweight="bold")
    if summary["drifted_sectors"]:
        lines = [
            f"DRIFT {d['side']} s=[{d['s_start_m']}..{d['s_end_m']}]m (inward {d['median_inward_shift_cm']} cm, p75={d['max_p75_residual_m']}m)"
            for d in summary["drifted_sectors"][:6]
        ]
        ax.text(
            0.02, 0.02, "\n".join(lines), transform=ax.transAxes, fontsize=8.5,
            color="white", bbox=dict(facecolor="#991b1b", alpha=0.85, boxstyle="round,pad=0.35"),
        )
    ax.set_xlabel("X [m]")
    ax.set_ylabel("Y [m]")
    ax.set_aspect("equal", adjustable="box")
    ax.legend(loc="upper right", markerscale=4, fontsize=8)
    fig.tight_layout()
    fig.savefig(str(out_png))
    plt.close(fig)


def _synthetic_self_test(map_arg: str, laser_x: float) -> int:
    yaml_path, map_name = _resolve_map_yaml(map_arg)
    img_ros, occupied, dist_edt, res, origin = _load_static_map(yaml_path)
    wps = _load_waypoints(yaml_path, map_name, occupied, origin, res)
    wx, wy, wpsi, ws, wdl, wdr, track_len = wps

    def _sim_scans(occ_grid: np.ndarray, seed: int) -> Dict[str, object]:
        rng = np.random.default_rng(seed)
        h, w = occ_grid.shape
        ox, oy = origin
        angles = np.linspace(-2.0, 2.0, 90)
        # 2 passes along the track (~180 frames) so visited sectors have >= 15 frames
        idxs = np.concatenate([np.arange(0, len(wx), 4), np.arange(0, len(wx), 4)])
        t_list, x_list, y_list, yaw_list, scans = [], [], [], [], []
        for k, wi in enumerate(idxs):
            t_s = k * 0.1
            cx, cy, cyaw = float(wx[wi]), float(wy[wi]), float(wpsi[wi])
            lx = cx + laser_x * math.cos(cyaw)
            ly = cy + laser_x * math.sin(cyaw)
            rngs = np.full(len(angles), 12.0, dtype=np.float64)
            for j, a in enumerate(angles):
                ang = cyaw + a
                ca, sa = math.cos(ang), math.sin(ang)
                for step_i in range(4, int(5.0 / res)):
                    d = step_i * res
                    px = int(round((lx + d * ca - ox) / res))
                    py = int(round((ly + d * sa - oy) / res))
                    if px < 0 or px >= w or py < 0 or py >= h or occ_grid[py, px]:
                        rngs[j] = max(0.16, d + rng.normal(0.0, 0.008))
                        break
            t_list.append(t_s)
            x_list.append(cx)
            y_list.append(cy)
            yaw_list.append(cyaw)
            scans.append((t_s, float(angles[0]), float(angles[1] - angles[0]), rngs))
        poses = {
            "t": np.asarray(t_list), "x": np.asarray(x_list), "y": np.asarray(y_list),
            "yaw": np.unwrap(np.asarray(yaw_list)), "vx": np.full(len(t_list), 3.0), "omega": np.zeros(len(t_list)),
        }
        return {"scans": scans, "map_topic": "/car_state/odom", "map_poses": poses, "odom_topic": None, "odom_poses": None, "drives": None, "imu": None}

    # 1. Clean map -> expect CLEAN_ENV (exit 0)
    s_clean, _, _, _ = analyze_environment(_sim_scans(occupied, seed=1), dist_edt, res, origin, wps, laser_x=laser_x)
    assert s_clean["verdict"] == "CLEAN_ENV" and s_clean["exit_code"] == 0, f"Clean test failed: {s_clean}"

    # 2. Shift LEFT wall inward by 20 cm over s in [10..14]m -> expect MAP_DRIFT (exit 2)
    occ_shifted = occupied.copy()
    h, w = occ_shifted.shape
    ox, oy = origin
    mask_s = (ws >= 10.0) & (ws <= 14.0)
    for wi in np.where(mask_s)[0]:
        nx, ny = -math.sin(wpsi[wi]), math.cos(wpsi[wi])
        d_wall = _raycast_wall_dist(wx[wi], wy[wi], nx, ny, occupied, origin, res)
        for off in np.arange(0.0, 0.22, 0.5 * res):
            px = int(round((wx[wi] + (d_wall - off) * nx - ox) / res))
            py = int(round((wy[wi] + (d_wall - off) * ny - oy) / res))
            if 1 <= px < w - 1 and 1 <= py < h - 1:
                occ_shifted[py - 1 : py + 2, px - 1 : px + 2] = True

    s_drift, px_d, py_d, pr_d = analyze_environment(_sim_scans(occ_shifted, seed=2), dist_edt, res, origin, wps, laser_x=laser_x)
    out_png = Path("/tmp/map_check_synthetic.png")
    _save_overlay_png(out_png, img_ros, res, origin, wps, px_d, py_d, pr_d, s_drift)
    assert s_drift["verdict"] == "MAP_DRIFT" and s_drift["exit_code"] == 2, f"Drift test failed: {s_drift}"
    assert out_png.is_file() and out_png.stat().st_size > 5000, "Overlay PNG missing or empty"
    print(json.dumps({"clean_case": s_clean, "drift_case": s_drift, "png": str(out_png)}, indent=2))
    print("[PASS] Synthetic map-drift self-test verified (CLEAN_ENV exit 0 + 20cm MAP_DRIFT exit 2 + PNG)!")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="4-Bucket Map Drift & Environment Diagnostic CLI")
    ap.add_argument("--map", default="ifac_roboracer", help="Map name or path to .yaml")
    ap.add_argument("--bag", default="", help="Path to rosbag2 directory")
    ap.add_argument("--live", action="store_true", help="Subscribe to live ROS 2 topics")
    ap.add_argument("--duration", type=float, default=25.0, help="Live capture duration [s]")
    ap.add_argument("--out", default="", help="Output overlay PNG path (default: out/map_check_<map>.png)")
    ap.add_argument("--json-out", default="", help="Optional JSON report output path")
    ap.add_argument("--laser-x", type=float, default=0.275, help="Laser-to-base_link x offset [m]")
    ap.add_argument("--wheelbase", type=float, default=0.300, help="Vehicle wheelbase [m]")
    ap.add_argument("--synthetic-test", action="store_true", help="Run built-in clean + 20cm wall-shift self-test")
    args = ap.parse_args()

    if args.synthetic_test:
        return _synthetic_self_test(args.map, args.laser_x)

    if not args.bag and not args.live:
        print("Error: specify either --bag <dir>, --live, or --synthetic-test.", file=sys.stderr)
        return 1

    yaml_path, map_name = _resolve_map_yaml(args.map)
    img_ros, occupied, dist_edt, res, origin = _load_static_map(yaml_path)
    wps = _load_waypoints(yaml_path, map_name, occupied, origin, res)

    streams = _load_bag_data(args.bag) if args.bag else _record_live_data(args.duration)
    summary, px, py, pr = analyze_environment(streams, dist_edt, res, origin, wps, laser_x=args.laser_x, wheelbase=args.wheelbase)

    out_png = Path(args.out) if args.out else (REPO_ROOT / "out" / f"map_check_{map_name}.png")
    _save_overlay_png(out_png, img_ros, res, origin, wps, px, py, pr, summary)
    summary["overlay_png"] = str(out_png)

    if args.json_out:
        jp = Path(args.json_out)
        jp.parent.mkdir(parents=True, exist_ok=True)
        with open(jp, "w") as f:
            json.dump(summary, f, indent=2)

    print(f"\n=== MAP CHECK VERDICT: {summary['verdict']} ({summary['status']}) ===")
    print(json.dumps(summary, indent=2))
    return int(summary["exit_code"])


if __name__ == "__main__":
    raise SystemExit(main())
