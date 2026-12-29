#!/usr/bin/env python3
"""5-Layer Full-Stack Diagnostic Benchmark for AutoDRIVE 3D Simulator.

Runs one or more full-stack variants sequentially against a live connected
AutoDRIVE Unity instance (via existing autodrive_bridge, launch_bridge:=false)
and measures all 5 autonomy layers:
  L1 Sensing     : /scan, /imu/data_raw, /odom rates
  L2 Localization: pos error (mean/p95/max), yaw error (deg), long/lat split vs IPS+IMU
  L3 Perception  : /perception/obstacles detections (false positives when solo, hits when H2H)
  L4 Planning    : /state distribution, /drive rate
  L5 Control     : speed tracking RMSE (target vs actual), laps, best lap, collisions
"""

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time
from collections import Counter
from typing import Dict, List, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from ackermann_msgs.msg import AckermannDriveStamped
from f110_msgs.msg import ObstacleArray
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool, Float32, Int32, String


def _yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def run_variant(
    name: str,
    map_name: str,
    launch_args: List[str],
    duration_s: float = 55.0,
    target_laps: int = 2,
) -> Dict:
    rclpy.init()
    node = Node(f"diag_{name}")
    qos = QoSProfile(
        durability=QoSDurabilityPolicy.VOLATILE,
        reliability=QoSReliabilityPolicy.RELIABLE,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=1,
    )

    # Pulse Unity reset cleanly
    rst_pub = node.create_publisher(Bool, "/autodrive/reset_command", qos)
    for val in (True, True, False, False):
        m = Bool()
        m.data = val
        rst_pub.publish(m)
        time.sleep(0.25)

    cmd = [
        "ros2", "launch", "autodrive_f110th_adapter", "autodrive_race.launch.py",
        f"map_name:={map_name}",
        "launch_bridge:=false",
        "launch_foxglove:=false",
    ] + launch_args

    proc = subprocess.Popen(
        cmd,
        cwd="/tmp",
        preexec_fn=os.setsid,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )

    counts = {"scan": 0, "imu": 0, "odom": 0, "cs_odom": 0, "drive": 0, "obs_msgs": 0, "obs_nonempty": 0}
    gt = {"ips": None, "yaw": None, "spd": 0.0, "peak_spd": 0.0, "laps": 0, "wall_coll": 0, "best_lap": 0.0}
    ctrl = {"target_v": None, "v_errs": []}
    loc = {"pos_errs": [], "yaw_errs_deg": [], "long_errs": [], "lat_errs": [], "lock_t": None}
    plan = {"states": Counter(), "v_coll": 0, "v_srcs": set()}

    t0 = time.monotonic()

    def cb_ips(m: Point):
        gt["ips"] = (float(m.x), float(m.y))

    def cb_imu_gt(m: Imu):
        gt["yaw"] = _yaw_from_quat(m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w)

    def cb_spd(m: Float32):
        v = float(m.data)
        gt["spd"] = v
        if v > gt["peak_spd"]:
            gt["peak_spd"] = v
        if ctrl["target_v"] is not None and (time.monotonic() - t0) > 3.0:
            ctrl["v_errs"].append(ctrl["target_v"] - v)

    def cb_cs(m: Odometry):
        counts["cs_odom"] += 1
        now = time.monotonic()
        if loc["lock_t"] is None:
            loc["lock_t"] = now - t0
        if gt["ips"] is not None and gt["yaw"] is not None and (now - t0) > 3.0:
            ex = m.pose.pose.position.x - gt["ips"][0]
            ey = m.pose.pose.position.y - gt["ips"][1]
            pos_e = math.hypot(ex, ey)
            eyaw = _yaw_from_quat(
                m.pose.pose.orientation.x,
                m.pose.pose.orientation.y,
                m.pose.pose.orientation.z,
                m.pose.pose.orientation.w,
            )
            dyaw = abs(math.degrees(_wrap_angle(eyaw - gt["yaw"])))
            # Decompose error in true vehicle frame (longitudinal vs lateral)
            c, s = math.cos(gt["yaw"]), math.sin(gt["yaw"])
            e_long = abs(ex * c + ey * s)
            e_lat = abs(-ex * s + ey * c)
            loc["pos_errs"].append(pos_e)
            loc["yaw_errs_deg"].append(dyaw)
            loc["long_errs"].append(e_long)
            loc["lat_errs"].append(e_lat)

    def cb_drive(m: AckermannDriveStamped):
        counts["drive"] += 1
        ctrl["target_v"] = float(m.drive.speed)

    def cb_obs(m: ObstacleArray):
        counts["obs_msgs"] += 1
        if len(m.obstacles) > 0:
            counts["obs_nonempty"] += 1

    def cb_vcoll(m: Bool):
        if m.data:
            plan["v_coll"] += 1

    node.create_subscription(Point, "/autodrive/roboracer_1/ips", cb_ips, qos)
    node.create_subscription(Imu, "/autodrive/roboracer_1/imu", cb_imu_gt, qos)
    node.create_subscription(Float32, "/autodrive/roboracer_1/speed", cb_spd, qos)
    node.create_subscription(Int32, "/autodrive/roboracer_1/lap_count", lambda m: gt.__setitem__("laps", int(m.data)), qos)
    node.create_subscription(Int32, "/autodrive/roboracer_1/collision_count", lambda m: gt.__setitem__("wall_coll", int(m.data)), qos)
    node.create_subscription(Float32, "/autodrive/roboracer_1/best_lap_time", lambda m: gt.__setitem__("best_lap", float(m.data)), qos)

    node.create_subscription(LaserScan, "/scan", lambda _: counts.__setitem__("scan", counts["scan"] + 1), 10)
    node.create_subscription(Imu, "/imu/data_raw", lambda _: counts.__setitem__("imu", counts["imu"] + 1), 10)
    node.create_subscription(Odometry, "/odom", lambda _: counts.__setitem__("odom", counts["odom"] + 1), 10)
    node.create_subscription(Odometry, "/car_state/odom", cb_cs, 10)
    node.create_subscription(AckermannDriveStamped, "/drive", cb_drive, 10)
    node.create_subscription(ObstacleArray, "/perception/obstacles", cb_obs, 10)
    node.create_subscription(String, "/state", lambda m: plan["states"].update([m.data]), 10)
    node.create_subscription(Bool, "/sim/ego_collision", cb_vcoll, 10)
    node.create_subscription(String, "/sim/collision_source", lambda m: plan["v_srcs"].add(m.data) if m.data != "none" else None, 10)

    try:
        while time.monotonic() - t0 < duration_s:
            rclpy.spin_once(node, timeout_sec=0.04)
            if gt["laps"] >= target_laps:
                break
    finally:
        elapsed = max(1e-3, time.monotonic() - t0)
        node.destroy_node()
        rclpy.shutdown()
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=4)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
        time.sleep(1.5)

    def _stats(arr: List[float]):
        if not arr:
            return {"mean": -1.0, "p95": -1.0, "max": -1.0}
        s = sorted(arr)
        return {
            "mean": round(sum(s) / len(s), 3),
            "p95": round(s[min(len(s) - 1, int(0.95 * len(s)))], 3),
            "max": round(s[-1], 3),
        }

    v_rmse = (
        round(math.sqrt(sum(e * e for e in ctrl["v_errs"]) / len(ctrl["v_errs"])), 3)
        if ctrl["v_errs"]
        else -1.0
    )
    bl = gt["best_lap"] if math.isfinite(gt["best_lap"]) else 0.0

    result = {
        "variant": name,
        "elapsed_s": round(elapsed, 1),
        "L1_rates_hz": {
            "scan": round(counts["scan"] / elapsed, 1),
            "imu": round(counts["imu"] / elapsed, 1),
            "odom": round(counts["odom"] / elapsed, 1),
            "drive": round(counts["drive"] / elapsed, 1),
        },
        "L2_localization": {
            "lock_t_s": round(loc["lock_t"], 2) if loc["lock_t"] is not None else -1.0,
            "pos_err_m": _stats(loc["pos_errs"]),
            "long_err_m": _stats(loc["long_errs"]),
            "lat_err_m": _stats(loc["lat_errs"]),
            "yaw_err_deg": _stats(loc["yaw_errs_deg"]),
        },
        "L3_perception": {
            "obs_msgs": counts["obs_msgs"],
            "obs_nonempty": counts["obs_nonempty"],
            "nonempty_pct": round(100.0 * counts["obs_nonempty"] / max(1, counts["obs_msgs"]), 1),
        },
        "L4_planning": {
            "states": dict(plan["states"]),
            "v_coll_ticks": plan["v_coll"],
            "v_srcs": sorted(plan["v_srcs"]),
        },
        "L5_control": {
            "laps": gt["laps"],
            "best_lap_s": round(bl, 2),
            "peak_spd_mps": round(gt["peak_spd"], 2),
            "speed_rmse_mps": v_rmse,
            "wall_collisions": gt["wall_coll"],
        },
    }
    print(f"RESULT_{name}: {json.dumps(result)}", flush=True)
    return result


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--map", default="autodrive1")
    parser.add_argument("--duration", type=float, default=55.0)
    parser.add_argument("--laps", type=int, default=2)
    args = parser.parse_args()

    variants = [
        (
            "A_GT_H2H",
            ["mode:=h2h", "ctrl_algo:=LATTICE", "localize:=false", "oracle:=false", "max_throttle:=0.22"],
        ),
        (
            "B_SYNPF_H2H",
            ["mode:=h2h", "ctrl_algo:=LATTICE", "localize:=true", "localizer:=synpf", "oracle:=false", "max_throttle:=0.22"],
        ),
        (
            "C_AMCL_H2H",
            ["mode:=h2h", "ctrl_algo:=LATTICE", "localize:=true", "localizer:=amcl", "oracle:=false", "max_throttle:=0.22"],
        ),
        (
            "D_GT_GHOST_STRESS",
            [
                "mode:=h2h", "ctrl_algo:=LATTICE", "localize:=false", "oracle:=false",
                "max_throttle:=0.22", "ghost_opponent_enable:=true", "ghost_opponent_speed_scale:=0.15",
                "ghost_opponent_start_s:=6.0", "stress_enable:=true", "stress_delay_ms:=35.0",
                "stress_lidar_dropout:=0.05",
            ],
        ),
    ]

    all_res = []
    for name, vargs in variants:
        print(f"\n=== Running {name} on {args.map} ===", flush=True)
        res = run_variant(name, args.map, vargs, duration_s=args.duration, target_laps=args.laps)
        all_res.append(res)

    print("\n=== FULLSTACK_AUDIT_COMPLETE ===", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
