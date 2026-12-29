#!/usr/bin/env python3
"""Randomized Q2 Static-Obstacle Monte Carlo Fuzzer (IFAC 2026).

Reuses a single live simulation session to run N seeded random 2-box Q2 layouts
varying arc position (s), lateral offset (d), and box size (0.30-0.50 m),
always guaranteeing >= min_gap passable clearance on at least one side.

Prints an honest zero-touch Q2 pass rate and a concrete failure taxonomy:
  - PERCEPTION_MISS_NEAR_WALL
  - PERCEPTION_MISS_BLIND_CORNER
  - LARGE_BOX_CLIP
  - CORNER_WALL_CLIP
  - OBSTACLE_CLIP_OTHER
  - RECOVERY_OR_TIMEOUT
"""

import argparse
import json
import math
import os
import random
import sys
import time
from collections import Counter
from typing import Dict, List, Optional, Tuple

import numpy as np
import rclpy
from f110_msgs.msg import ObstacleArray, WpntArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray


def _yaw_to_quat(yaw: float) -> Tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(0.5 * yaw), math.cos(0.5 * yaw))


def _wrap_s_diff(a: float, b: float, track_len: float) -> float:
    return (a - b + 0.5 * track_len) % track_len - 0.5 * track_len


def _circ_dist(a: float, b: float, track_len: float) -> float:
    d = abs(a - b) % track_len
    return min(d, track_len - d)


class Q2ObstacleFuzzer(Node):
    def __init__(self, map_name: str, min_size: float, max_size: float, min_gap: float) -> None:
        super().__init__("q2_obstacle_fuzzer")
        self.map_name = map_name
        self.min_size = float(min_size)
        self.max_size = float(max_size)
        self.min_gap = float(min_gap)

        self.wpnts = []
        self.wp_s: Optional[np.ndarray] = None
        self.wp_x: Optional[np.ndarray] = None
        self.wp_y: Optional[np.ndarray] = None
        self.wp_psi: Optional[np.ndarray] = None
        self.wp_k: Optional[np.ndarray] = None
        self.wp_dl: Optional[np.ndarray] = None
        self.wp_dr: Optional[np.ndarray] = None
        self.track_len: float = 0.0

        self.ego_xy: Optional[Tuple[float, float]] = None
        self.ego_s: Optional[float] = None
        self.state: str = "?"
        self.coll: bool = False
        self.coll_src: str = "none"
        self.det_obs: List[Tuple[float, float]] = []

        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(WpntArray, "/global_waypoints", self._wpnts_cb, latched_qos)
        self.create_subscription(WpntArray, "/global_waypoints", self._wpnts_cb, 10)
        self.create_subscription(Odometry, "/car_state/odom", self._odom_cb, 10)
        self.create_subscription(String, "/state", self._state_cb, 10)
        self.create_subscription(Bool, "/sim/ego_collision", self._coll_cb, 10)
        self.create_subscription(String, "/sim/collision_source", self._src_cb, 10)
        self.create_subscription(ObstacleArray, "/perception/obstacles", self._obs_cb, 10)

        self.pub_init = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.pub_actors = self.create_publisher(MarkerArray, "/sim/actors", 10)

    def _wpnts_cb(self, msg: WpntArray) -> None:
        if self.wp_s is not None or not msg.wpnts:
            return
        self.wpnts = list(msg.wpnts)
        self.wp_s = np.array([w.s_m for w in msg.wpnts], dtype=np.float64)
        self.wp_x = np.array([w.x_m for w in msg.wpnts], dtype=np.float64)
        self.wp_y = np.array([w.y_m for w in msg.wpnts], dtype=np.float64)
        self.wp_psi = np.array([w.psi_rad for w in msg.wpnts], dtype=np.float64)
        self.wp_k = np.array([w.kappa_radpm for w in msg.wpnts], dtype=np.float64)
        self.wp_dl = np.array([w.d_left for w in msg.wpnts], dtype=np.float64)
        self.wp_dr = np.array([w.d_right for w in msg.wpnts], dtype=np.float64)
        self.track_len = float(self.wp_s[-1])

    def _odom_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        self.ego_xy = (float(p.x), float(p.y))
        if self.wp_x is not None:
            d2 = (self.wp_x - p.x) ** 2 + (self.wp_y - p.y) ** 2
            self.ego_s = float(self.wp_s[int(np.argmin(d2))])

    def _state_cb(self, msg: String) -> None:
        self.state = str(msg.data)

    def _coll_cb(self, msg: Bool) -> None:
        self.coll = bool(msg.data)

    def _src_cb(self, msg: String) -> None:
        self.coll_src = str(msg.data)

    def _obs_cb(self, msg: ObstacleArray) -> None:
        self.det_obs = [(float(o.s_center), float(o.d_center)) for o in msg.obstacles]

    def wait_ready(self, timeout_s: float = 20.0) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.wp_s is not None and self.ego_xy is not None:
                return True
        return False

    def publish_actors(self, obs_list: List[Dict], delete_all: bool = False) -> None:
        ma = MarkerArray()
        ns = f"sim_studio_obstacles:{self.map_name}"
        if delete_all:
            m = Marker()
            m.header.frame_id = "map"
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = ns
            m.id = 0
            m.action = Marker.DELETEALL
            ma.markers.append(m)
            self.pub_actors.publish(ma)
            return
        for obs in obs_list:
            m = Marker()
            m.header.frame_id = "map"
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = ns
            m.id = int(obs["id"])
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x = float(obs["x"])
            m.pose.position.y = float(obs["y"])
            m.pose.position.z = 0.175
            _, _, qz, qw = _yaw_to_quat(float(obs["yaw"]))
            m.pose.orientation.z = qz
            m.pose.orientation.w = qw
            m.scale.x = float(obs["size"])
            m.scale.y = float(obs["size"])
            m.scale.z = 0.35
            m.color.r = 0.95
            m.color.g = 0.35
            m.color.b = 0.10
            m.color.a = 0.90
            ma.markers.append(m)
        self.pub_actors.publish(ma)

    def teleport_to_start(self) -> bool:
        sx, sy, syaw = float(self.wp_x[0]), float(self.wp_y[0]), float(self.wp_psi[0])
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = sx
        msg.pose.pose.position.y = sy
        _, _, qz, qw = _yaw_to_quat(syaw)
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        self.pub_actors.publish(MarkerArray())
        self.publish_actors([], delete_all=True)
        for _ in range(3):
            self.pub_init.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)

        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.ego_xy is not None:
                dist = math.hypot(self.ego_xy[0] - sx, self.ego_xy[1] - sy)
                if dist < 1.2 and not self.coll and not self.state.startswith("RECOVERY"):
                    return True
        return False

    def sample_two_obstacles(self, rng: random.Random) -> List[Dict]:
        L = self.track_len
        min_sep = max(6.0, 0.20 * L)
        s_lo = min(5.0, 0.12 * L)
        s_hi = max(s_lo + 1.0, L - min(4.0, 0.10 * L))
        chosen: List[Dict] = []

        for attempt in range(400):
            if len(chosen) == 2:
                break
            idx = rng.randrange(len(self.wp_s))
            s = float(self.wp_s[idx])
            if not (s_lo <= s <= s_hi):
                continue
            if any(_circ_dist(s, o["s_m"], L) < min_sep for o in chosen):
                continue
            sz = rng.uniform(self.min_size, self.max_size)
            dl = float(self.wp_dl[idx])
            dr = float(self.wp_dr[idx])
            d_lo = -dr + sz * 0.5 + 0.08
            d_hi = dl - sz * 0.5 - 0.08
            if d_lo > d_hi:
                continue
            # Sample across left / center / right while guaranteeing >= min_gap on one side
            d = rng.uniform(d_lo, d_hi)
            gap_l = dl - (d + sz * 0.5)
            gap_r = dr + (d - sz * 0.5)
            if max(gap_l, gap_r) < self.min_gap:
                continue
            psi = float(self.wp_psi[idx])
            x = float(self.wp_x[idx]) - d * math.sin(psi)
            y = float(self.wp_y[idx]) + d * math.cos(psi)
            chosen.append({
                "id": len(chosen) + 1,
                "s_m": round(s, 2),
                "d_m": round(d, 3),
                "x": x,
                "y": y,
                "yaw": psi,
                "kappa": round(float(self.wp_k[idx]), 3),
                "size": round(sz, 3),
                "wall_clr_m": round(min(gap_l, gap_r), 3),
                "pass_gap_m": round(max(gap_l, gap_r), 3),
                "first_detect_m": None,
                "matched_frames": 0,
            })
        return chosen

    def run_trial(self, trial_idx: int, rng: random.Random, timeout_s: float) -> Dict:
        ok_reset = self.teleport_to_start()
        obs_list = self.sample_two_obstacles(rng)
        if len(obs_list) < 2:
            return {"trial": trial_idx, "passed": False, "reason": "SAMPLING_FAILED", "obstacles": obs_list}

        self.publish_actors(obs_list)
        last_pub = time.monotonic()
        t0 = last_pub
        prev_s = self.ego_s if self.ego_s is not None else 0.0
        prog = 0.0
        coll_seen = False
        coll_src = "none"
        coll_s = None
        rec_seen = False

        while (time.monotonic() - t0) < timeout_s and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)
            now = time.monotonic()
            if now - last_pub >= 0.5:
                self.publish_actors(obs_list)
                last_pub = now

            if self.ego_s is not None:
                ds = _wrap_s_diff(self.ego_s, prev_s, self.track_len)
                if -0.5 < ds < 3.0:
                    prog += ds
                prev_s = self.ego_s

                # Track perception first-detect distance per obstacle
                for obs in obs_list:
                    ds_ahead = (obs["s_m"] - self.ego_s) % self.track_len
                    for ds_o, dd_o in self.det_obs:
                        if _circ_dist(ds_o, obs["s_m"], self.track_len) < 0.70 and abs(dd_o - obs["d_m"]) < 0.65:
                            obs["matched_frames"] += 1
                            if obs["first_detect_m"] is None and ds_ahead < 12.0:
                                obs["first_detect_m"] = round(float(ds_ahead), 2)

            if self.state.startswith("RECOVERY"):
                rec_seen = True
            if self.coll:
                coll_seen = True
                coll_src = self.coll_src
                coll_s = self.ego_s
                break
            if prog >= self.track_len - 0.5:
                break

        elapsed = time.monotonic() - t0
        passed = (prog >= self.track_len - 0.5) and (not coll_seen) and (not rec_seen)
        reason = "PASS"
        nearest_obs = None
        if not passed:
            if coll_seen:
                if coll_s is not None:
                    nearest_obs = min(obs_list, key=lambda o: _circ_dist(coll_s, o["s_m"], self.track_len))
                    dist_to_obs = _circ_dist(coll_s, nearest_obs["s_m"], self.track_len)
                else:
                    dist_to_obs = 99.0

                is_wall = ("wall" in coll_src.lower()) or (dist_to_obs > 1.8)
                if is_wall and dist_to_obs <= 3.5:
                    reason = "CORNER_WALL_CLIP"
                elif is_wall:
                    reason = "CORNER_WALL_CLIP"
                elif nearest_obs is not None:
                    fd = nearest_obs["first_detect_m"]
                    if nearest_obs["wall_clr_m"] < 0.35 and (fd is None or fd < 1.8):
                        reason = "PERCEPTION_MISS_NEAR_WALL"
                    elif abs(nearest_obs["kappa"]) > 0.45 and (fd is None or fd < 2.5):
                        reason = "PERCEPTION_MISS_BLIND_CORNER"
                    elif nearest_obs["size"] >= 0.42:
                        reason = "LARGE_BOX_CLIP"
                    else:
                        reason = "OBSTACLE_CLIP_OTHER"
                else:
                    reason = "OBSTACLE_CLIP_OTHER"
            else:
                reason = "RECOVERY_OR_TIMEOUT"

        return {
            "trial": trial_idx,
            "passed": passed,
            "reason": reason,
            "reset_ok": ok_reset,
            "elapsed_s": round(elapsed, 2),
            "progress_m": round(prog, 2),
            "coll_src": coll_src,
            "coll_s": round(coll_s, 2) if coll_s is not None else None,
            "recovery": rec_seen,
            "obstacles": obs_list,
        }


def _print_summary(map_name: str, results: List[Dict]) -> Dict:
    total = len(results)
    n_pass = sum(1 for r in results if r["passed"])
    reasons = Counter(r["reason"] for r in results if not r["passed"])

    small_ok = small_tot = large_ok = large_tot = 0
    straight_ok = straight_tot = corner_ok = corner_tot = 0
    for r in results:
        if r["reason"] == "SAMPLING_FAILED" or not r["obstacles"]:
            continue
        max_sz = max(o["size"] for o in r["obstacles"])
        max_k = max(abs(o["kappa"]) for o in r["obstacles"])
        if max_sz < 0.40:
            small_tot += 1
            small_ok += int(r["passed"])
        else:
            large_tot += 1
            large_ok += int(r["passed"])
        if max_k < 0.35:
            straight_tot += 1
            straight_ok += int(r["passed"])
        else:
            corner_tot += 1
            corner_ok += int(r["passed"])

    print(f"\n=== RANDOMIZED Q2 SUMMARY: {map_name} ===")
    print(f"  Zero-touch PASS : {n_pass}/{total} ({100.0 * n_pass / max(1, total):.1f}%)")
    print(f"  By max box size : <0.40m={small_ok}/{small_tot} | >=0.40m={large_ok}/{large_tot}")
    print(f"  By max |kappa|  : <0.35={straight_ok}/{straight_tot} | >=0.35={corner_ok}/{corner_tot}")
    if reasons:
        print("  Failure taxonomy:")
        for k, v in reasons.most_common():
            print(f"    - {k:28s}: {v}")
    else:
        print("  Failure taxonomy: NONE (100% zero-touch!)")

    return {
        "map": map_name,
        "total": total,
        "passed": n_pass,
        "pass_rate_pct": round(100.0 * n_pass / max(1, total), 1),
        "failure_counts": dict(reasons),
        "by_size": {"lt_0.40": [small_ok, small_tot], "ge_0.40": [large_ok, large_tot]},
        "by_curvature": {"lt_0.35": [straight_ok, straight_tot], "ge_0.35": [corner_ok, corner_tot]},
        "trials": results,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="Randomized Q2 Static-Obstacle Monte Carlo Fuzzer")
    ap.add_argument("--map", default="ifac_roboracer")
    ap.add_argument("--trials", type=int, default=20)
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--min-size", type=float, default=0.30)
    ap.add_argument("--max-size", type=float, default=0.50)
    ap.add_argument("--min-gap", type=float, default=0.60)
    ap.add_argument("--timeout", type=float, default=22.0)
    ap.add_argument("--json-out", default="")
    args = ap.parse_args()

    rclpy.init()
    node = Q2ObstacleFuzzer(args.map, args.min_size, args.max_size, args.min_gap)
    rng = random.Random(args.seed)
    results: List[Dict] = []
    try:
        if not node.wait_ready(20.0):
            print("Error: timed out waiting for /global_waypoints and /car_state/odom", file=sys.stderr)
            return 1
        print(f"Running {args.trials} random Q2 2-box trials on {args.map} (L={node.track_len:.2f}m, seed={args.seed})...")
        for i in range(1, args.trials + 1):
            res = node.run_trial(i, rng, args.timeout)
            results.append(res)
            obs_str = " | ".join(
                f"s={o['s_m']:.1f} d={o['d_m']:+.2f} sz={o['size']:.2f} k={o['kappa']:+.2f} fd={o['first_detect_m']}"
                for o in res["obstacles"]
            )
            tag = "PASS" if res["passed"] else res["reason"]
            print(f"  [{i:02d}/{args.trials:02d}] {tag:28s} t={res.get('elapsed_s', 0):5.1f}s | {obs_str}", flush=True)
    finally:
        node.publish_actors([], delete_all=True)
        node.destroy_node()
        rclpy.shutdown()

    summary = _print_summary(args.map, results)
    if args.json_out:
        os.makedirs(os.path.dirname(args.json_out) or ".", exist_ok=True)
        with open(args.json_out, "w") as f:
            json.dump(summary, f, indent=2)
        print(f"  Saved JSON: {args.json_out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
