#!/usr/bin/env python3
"""Brute-Force H2H Scenario Matrix Fuzzer.

Teleports ego directly behind the opponent across N diverse track locations
(straights, turn entries, apexes) and gap distances via /initialpose and
/goal_pose, eliminating wait time and isolating failures into Perception,
Planner, or Controller layers.
"""

import argparse
from collections import deque
import math
import sys
import time
from typing import Deque, Dict, List, Optional, Tuple

import numpy as np
import rclpy
from f110_msgs.msg import ObstacleArray, OTWpntArray, WpntArray
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, String


def _yaw_to_quat(yaw: float) -> Tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(0.5 * yaw), math.cos(0.5 * yaw))


class ScenarioFuzzer(Node):
    """Automated H2H scenario matrix fuzzer using Gym teleport topics."""

    def __init__(self) -> None:
        super().__init__("scenario_fuzzer")

        self.wpnts_s: Optional[np.ndarray] = None
        self.wpnts_x: Optional[np.ndarray] = None
        self.wpnts_y: Optional[np.ndarray] = None
        self.wpnts_psi: Optional[np.ndarray] = None
        self.wpnts_k: Optional[np.ndarray] = None
        self.track_len: float = 0.0

        self.ego_pose: Optional[Tuple[float, float, float]] = None
        self.opp_pose: Optional[Tuple[float, float, float]] = None
        self.ego_s: Optional[float] = None
        self.opp_s: Optional[float] = None
        self.state: str = "?"
        self.coll: bool = False
        self.coll_src: str = "none"
        self.obs_list: List[Tuple[float, float, float]] = []
        self.ot_len: int = 0
        self.blackbox: Deque[Dict] = deque(maxlen=20)

        self.ego_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.opp_pub = self.create_publisher(PoseStamped, "/goal_pose", 10)

        self.create_subscription(WpntArray, "/global_waypoints", self._wpnts_cb, 10)
        self.create_subscription(Odometry, "/car_state/odom", self._ego_cb, 10)
        self.create_subscription(Odometry, "/opp_racecar/odom", self._opp_cb, 10)
        self.create_subscription(String, "/state", self._state_cb, 10)
        self.create_subscription(Bool, "/sim/ego_collision", self._coll_cb, 10)
        self.create_subscription(String, "/sim/collision_source", self._src_cb, 10)
        self.create_subscription(ObstacleArray, "/perception/obstacles", self._obs_cb, 10)
        self.create_subscription(OTWpntArray, "/planner/avoidance/otwpnts", self._ot_cb, 10)

    def _wpnts_cb(self, msg: WpntArray) -> None:
        if self.wpnts_x is not None or not msg.wpnts:
            return
        self.wpnts_s = np.array([w.s_m for w in msg.wpnts], dtype=np.float64)
        self.wpnts_x = np.array([w.x_m for w in msg.wpnts], dtype=np.float64)
        self.wpnts_y = np.array([w.y_m for w in msg.wpnts], dtype=np.float64)
        self.wpnts_psi = np.array([w.psi_rad for w in msg.wpnts], dtype=np.float64)
        self.wpnts_k = np.array([w.kappa_radpm for w in msg.wpnts], dtype=np.float64)
        self.track_len = float(self.wpnts_s[-1])

    def _nearest_s(self, x: float, y: float) -> float:
        if self.wpnts_x is None:
            return 0.0
        d2 = (self.wpnts_x - x) ** 2 + (self.wpnts_y - y) ** 2
        return float(self.wpnts_s[int(np.argmin(d2))])

    def _ego_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.ego_pose = (float(p.x), float(p.y), yaw)
        if self.wpnts_x is not None:
            self.ego_s = self._nearest_s(self.ego_pose[0], self.ego_pose[1])

    def _opp_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.opp_pose = (float(p.x), float(p.y), yaw)
        if self.wpnts_x is not None:
            self.opp_s = self._nearest_s(self.opp_pose[0], self.opp_pose[1])

    def _state_cb(self, msg: String) -> None:
        self.state = msg.data.strip()

    def _coll_cb(self, msg: Bool) -> None:
        self.coll = bool(msg.data)

    def _src_cb(self, msg: String) -> None:
        self.coll_src = msg.data.strip()

    def _obs_cb(self, msg: ObstacleArray) -> None:
        self.obs_list = [(float(o.s_center), float(o.d_center), float(o.vs)) for o in msg.obstacles]

    def _ot_cb(self, msg: OTWpntArray) -> None:
        self.ot_len = len(msg.wpnts)

    def _pose_at_s(self, s_target: float, d_offset: float = 0.0) -> Tuple[float, float, float, float]:
        s_mod = s_target % self.track_len
        idx = int(np.argmin(np.abs(self.wpnts_s - s_mod)))
        x = float(self.wpnts_x[idx])
        y = float(self.wpnts_y[idx])
        psi = float(self.wpnts_psi[idx])
        kappa = float(self.wpnts_k[idx])
        nx, ny = -math.sin(psi), math.cos(psi)
        return x + d_offset * nx, y + d_offset * ny, psi, kappa

    def teleport(self, s_opp: float, gap_m: float, d_opp: float = 0.0) -> Tuple[float, bool]:
        """Teleport opponent to s_opp and ego gap_m behind it."""
        ox, oy, opsi, okappa = self._pose_at_s(s_opp, d_opp)
        ex, ey, epsi, _ = self._pose_at_s(s_opp - gap_m, 0.0)

        now = self.get_clock().now().to_msg()
        opp_msg = PoseStamped()
        opp_msg.header.stamp = now
        opp_msg.header.frame_id = "map"
        opp_msg.pose.position.x = ox
        opp_msg.pose.position.y = oy
        qx, qy, qz, qw = _yaw_to_quat(opsi)
        opp_msg.pose.orientation.x = qx
        opp_msg.pose.orientation.y = qy
        opp_msg.pose.orientation.z = qz
        opp_msg.pose.orientation.w = qw

        ego_msg = PoseWithCovarianceStamped()
        ego_msg.header.stamp = now
        ego_msg.header.frame_id = "map"
        ego_msg.pose.pose.position.x = ex
        ego_msg.pose.pose.position.y = ey
        ex_q, ey_q, ez_q, ew_q = _yaw_to_quat(epsi)
        ego_msg.pose.pose.orientation.x = ex_q
        ego_msg.pose.pose.orientation.y = ey_q
        ego_msg.pose.pose.orientation.z = ez_q
        ego_msg.pose.pose.orientation.w = ew_q

        self.opp_pub.publish(opp_msg)
        self.ego_pub.publish(ego_msg)
        is_turn = abs(okappa) >= 0.25
        return okappa, is_turn

    def _attribute_failure(self, reason: str) -> str:
        if not self.blackbox:
            return "UNKNOWN"
        last = list(self.blackbox)[-1]
        if last["obs_count"] == 0:
            return f"PERCEPTION (0 obstacles seen before {reason})"
        if last["state"] in ("TRAILING", "GB_TRACK") and last["ot_len"] == 0:
            return f"PLANNER (stayed in {last['state']} with 0 otwpnts)"
        if "RECOVERY" in last["state"]:
            return f"RECOVERY ({reason})"
        return f"CONTROLLER/PLANNER (state={last['state']}, otwpnts={last['ot_len']})"

    def run_case(self, case_id: int, s_opp: float, gap_m: float, d_opp: float, timeout_s: float) -> Dict:
        self.blackbox.clear()
        kappa, is_turn = self.teleport(s_opp, gap_m, d_opp)
        # Let Gym reset & nodes settle.
        t_settle = time.monotonic() + 0.45
        while time.monotonic() < t_settle:
            rclpy.spin_once(self, timeout_sec=0.02)

        t0 = time.monotonic()
        saw_behind = False
        min_dist = 999.0
        while time.monotonic() - t0 < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.ego_pose is None or self.opp_pose is None or self.ego_s is None or self.opp_s is None:
                continue

            dist = math.hypot(self.ego_pose[0] - self.opp_pose[0], self.ego_pose[1] - self.opp_pose[1])
            min_dist = min(min_dist, dist)
            rel_s = (self.opp_s - self.ego_s + 0.5 * self.track_len) % self.track_len - 0.5 * self.track_len

            self.blackbox.append({
                "state": self.state,
                "obs_count": len(self.obs_list),
                "ot_len": self.ot_len,
                "rel_s": rel_s,
            })

            if self.coll:
                layer = self._attribute_failure(f"coll:{self.coll_src}")
                return {"id": case_id, "s": s_opp, "turn": is_turn, "kappa": kappa, "gap": gap_m,
                        "ok": False, "reason": f"COLLISION({self.coll_src})", "layer": layer, "min_d": min_dist}

            if "RECOVERY" in self.state:
                layer = self._attribute_failure("recovery")
                return {"id": case_id, "s": s_opp, "turn": is_turn, "kappa": kappa, "gap": gap_m,
                        "ok": False, "reason": f"RECOVERY({self.state})", "layer": layer, "min_d": min_dist}

            if rel_s > 0.3:
                saw_behind = True
            elif saw_behind and rel_s < -0.8:
                return {"id": case_id, "s": s_opp, "turn": is_turn, "kappa": kappa, "gap": gap_m,
                        "ok": True, "reason": f"PASSED({time.monotonic() - t0:.1f}s)", "layer": "-", "min_d": min_dist}

        layer = self._attribute_failure("timeout")
        return {"id": case_id, "s": s_opp, "turn": is_turn, "kappa": kappa, "gap": gap_m,
                "ok": False, "reason": "TIMEOUT", "layer": layer, "min_d": min_dist}


def main() -> int:
    parser = argparse.ArgumentParser(description="Brute-force H2H overtaking scenario matrix fuzzer")
    parser.add_argument("--cases", type=int, default=12, help="Number of evenly spaced track positions to test")
    parser.add_argument("--gap", type=float, default=2.2, help="Initial ego-to-opp gap in meters")
    parser.add_argument("--timeout", type=float, default=8.0, help="Per-case timeout in seconds")
    args = parser.parse_args()

    rclpy.init()
    node = ScenarioFuzzer()

    t_wait = time.monotonic() + 10.0
    while (node.wpnts_x is None or node.ego_pose is None or node.opp_pose is None) and time.monotonic() < t_wait:
        rclpy.spin_once(node, timeout_sec=0.05)

    if node.wpnts_x is None or node.opp_pose is None:
        print("[FUZZ] ERROR: Missing /global_waypoints or /opp_racecar/odom (launch with SIM=true OPP=true).", file=sys.stderr)
        node.destroy_node()
        rclpy.shutdown()
        return 2

    s_positions = np.linspace(0.0, node.track_len, args.cases, endpoint=False)
    results = []
    print(f"[FUZZ] Running {args.cases} teleported H2H scenarios (track={node.track_len:.1f}m, gap={args.gap:.1f}m, timeout={args.timeout:.1f}s)...")
    for i, s_opp in enumerate(s_positions, 1):
        res = node.run_case(i, float(s_opp), args.gap, 0.0, args.timeout)
        results.append(res)
        tag = "PASS" if res["ok"] else "FAIL"
        kind = "TURN" if res["turn"] else "STR "
        print(f"  [{tag}] #{res['id']:02d} s={res['s']:5.1f}m ({kind} k={res['kappa']:+.2f}) "
              f"min_d={res['min_d']:.2f}m -> {res['reason']} | {res['layer']}", flush=True)

    passed = sum(1 for r in results if r["ok"])
    turns = [r for r in results if r["turn"]]
    straights = [r for r in results if not r["turn"]]
    print("\n=== FUZZ MATRIX SUMMARY ===")
    print(f"  Total    : {passed}/{len(results)} passed")
    if straights:
        print(f"  Straights: {sum(r['ok'] for r in straights)}/{len(straights)} passed")
    if turns:
        print(f"  Turns    : {sum(r['ok'] for r in turns)}/{len(turns)} passed")

    node.destroy_node()
    rclpy.shutdown()
    return 0 if passed == len(results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
