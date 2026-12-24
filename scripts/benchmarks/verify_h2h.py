#!/usr/bin/env python3
"""Ground-Truth Head-to-Head Overtake & Zero-Collision Verifier.

Evaluates real geometric passes, 2D clearance, stalls, state chatter,
and simulator collision outcomes using /car_state/odom, /opp_racecar/odom,
/global_waypoints, /state, /sim/ego_collision, and /sim/collision_source.
"""

import argparse
from collections import deque
import math
import sys
import time
from typing import Deque, List, Optional, Tuple

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from f110_msgs.msg import ObstacleArray, OTWpntArray, WpntArray
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, String


class H2HVerifier(Node):
    """Verifies true geometric overtaking and zero-collision execution."""

    def __init__(self, target_laps: int = 5, min_passes: int = 1, timeout_sec: float = 60.0) -> None:
        super().__init__("h2h_verifier")
        self.target_laps = target_laps
        self.min_passes = min_passes
        self.timeout_sec = timeout_sec
        self.t0 = time.monotonic()

        self.track_xy: Optional[np.ndarray] = None
        self.track_s: Optional[np.ndarray] = None
        self.track_len: float = 0.0

        self.ego_pose: Optional[Tuple[float, float, float]] = None
        self.opp_pose: Optional[Tuple[float, float, float]] = None
        self.ego_s: Optional[float] = None
        self.opp_s: Optional[float] = None
        self.prev_ego_s: Optional[float] = None
        self.laps: int = 0

        self.state: str = "?"
        self.last_state: Optional[str] = None
        self.state_enter_t: float = self.t0
        self.transitions: int = 0
        self.short_overtakes: int = 0
        self.recoveries: int = 0

        self.coll_src: str = "none"
        self.prev_coll: bool = False
        self.collisions: int = 0
        self.collision_events: List[str] = []

        self.min_opp_dist: float = 999.0
        self.ego_stall_start: Optional[float] = None
        self.opp_stall_start: Optional[float] = None
        self.stall_events: int = 0
        self.ego_anchor_xy: Optional[Tuple[float, float]] = None
        self.ego_anchor_t: float = self.t0
        self.abort_reason: Optional[str] = None

        # Geometric pass state machine: IDLE -> BEHIND -> ALONGSIDE -> PASSED
        self.pass_phase: str = "IDLE"
        self.pass_min_dist: float = 999.0
        self.pass_start_t: float = 0.0
        self.pass_had_collision: bool = False
        self.true_passes: int = 0
        self.failed_passes: int = 0

        # Rolling 2-second black-box ring buffer (~20 Hz -> 40 frames)
        self.ego_d: float = 0.0
        self.obs_summary: str = "0[]"
        self.ot_len: int = 0
        self.cmd: Tuple[float, float] = (0.0, 0.0)
        self.last_bb_t: float = 0.0
        self.blackbox: Deque[str] = deque(maxlen=40)
        self.bb_dumps: int = 0

        self.create_subscription(WpntArray, "/global_waypoints", self._wpnts_cb, 10)
        self.create_subscription(Odometry, "/car_state/odom", self._ego_cb, 10)
        self.create_subscription(Odometry, "/car_state/frenet/odom", self._frenet_cb, 10)
        self.create_subscription(Odometry, "/opp_racecar/odom", self._opp_cb, 10)
        self.create_subscription(ObstacleArray, "/perception/obstacles", self._obs_cb, 10)
        self.create_subscription(OTWpntArray, "/planner/avoidance/otwpnts", self._ot_cb, 10)
        self.create_subscription(AckermannDriveStamped, "/drive", self._drive_cb, 10)
        self.create_subscription(String, "/state", self._state_cb, 10)
        self.create_subscription(Bool, "/sim/ego_collision", self._coll_cb, 10)
        self.create_subscription(String, "/sim/collision_source", self._src_cb, 10)

    def _frenet_cb(self, msg: Odometry) -> None:
        self.ego_d = float(msg.pose.pose.position.y)

    def _obs_cb(self, msg: ObstacleArray) -> None:
        items = [f"({o.s_center:.1f},{o.d_center:.2f},v={o.vs:.1f})" for o in msg.obstacles[:3]]
        self.obs_summary = f"{len(msg.obstacles)}[{','.join(items)}]"

    def _ot_cb(self, msg: OTWpntArray) -> None:
        self.ot_len = len(msg.wpnts)

    def _drive_cb(self, msg: AckermannDriveStamped) -> None:
        self.cmd = (float(msg.drive.speed), float(msg.drive.steering_angle))

    def _dump_blackbox(self, reason: str) -> None:
        if self.bb_dumps >= 3 or not self.blackbox:
            return
        self.bb_dumps += 1
        print(f"\n--- [BLACKBOX #{self.bb_dumps}: {reason}] (last 2.0s) ---", flush=True)
        # Print every 2nd entry (~10 Hz) for concise readability
        entries = list(self.blackbox)[::2]
        for line in entries:
            print(f"  {line}", flush=True)
        print("-" * 60, flush=True)

    def _wpnts_cb(self, msg: WpntArray) -> None:
        if self.track_xy is not None or not msg.wpnts:
            return
        self.track_xy = np.asarray([(w.x_m, w.y_m) for w in msg.wpnts], dtype=np.float64)
        self.track_s = np.asarray([w.s_m for w in msg.wpnts], dtype=np.float64)
        self.track_len = float(self.track_s[-1] + 0.1) if len(self.track_s) > 0 else 0.0

    def _project_s(self, x: float, y: float) -> Optional[float]:
        if self.track_xy is None or self.track_s is None:
            return None
        d2 = (self.track_xy[:, 0] - x) ** 2 + (self.track_xy[:, 1] - y) ** 2
        return float(self.track_s[int(np.argmin(d2))])

    def _ego_cb(self, msg: Odometry) -> None:
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        v = msg.twist.twist.linear.x
        self.ego_pose = (x, y, v)
        s = self._project_s(x, y)
        if s is not None:
            if self.prev_ego_s is not None and self.track_len > 1.0:
                if self.prev_ego_s > 0.75 * self.track_len and s < 0.25 * self.track_len:
                    self.laps += 1
                    print(f"[LAP {self.laps}] t={time.monotonic()-self.t0:.2f}s", flush=True)
            self.prev_ego_s = s
            self.ego_s = s
        self._evaluate_step()

    def _opp_cb(self, msg: Odometry) -> None:
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        v = msg.twist.twist.linear.x
        self.opp_pose = (x, y, v)
        self.opp_s = self._project_s(x, y)
        self._evaluate_step()

    def _src_cb(self, msg: String) -> None:
        self.coll_src = msg.data

    def _coll_cb(self, msg: Bool) -> None:
        if msg.data and not self.prev_coll:
            self.collisions += 1
            self.pass_had_collision = True
            t = time.monotonic() - self.t0
            ev = f"t={t:.2f}s src={self.coll_src} state={self.state} min_dist={self.min_opp_dist:.2f}m"
            self.collision_events.append(ev)
            print(f"[COLLISION #{self.collisions}] {ev}", flush=True)
            self._dump_blackbox(f"COLLISION {ev}")
        self.prev_coll = msg.data

    def _state_cb(self, msg: String) -> None:
        now = time.monotonic()
        if msg.data != self.last_state:
            if self.last_state == "OVERTAKE" and (now - self.state_enter_t) < 0.40:
                self.short_overtakes += 1
            if "RECOVERY" in msg.data and (self.last_state is None or "RECOVERY" not in self.last_state):
                self.recoveries += 1
                print(f"[RECOVERY #{self.recoveries}] t={now-self.t0:.2f}s ({self.last_state} -> {msg.data})", flush=True)
            self.transitions += 1
            self.last_state = msg.data
            self.state_enter_t = now
        self.state = msg.data

    def _evaluate_step(self) -> None:
        if self.ego_pose is None or self.opp_pose is None or self.ego_s is None or self.opp_s is None:
            return
        if self.track_len <= 1.0:
            return

        now = time.monotonic()
        dist = math.hypot(self.ego_pose[0] - self.opp_pose[0], self.ego_pose[1] - self.opp_pose[1])
        self.min_opp_dist = min(self.min_opp_dist, dist)

        # Coordinate-based deadlock fail-fast (<0.10m movement over 3.0s)
        if now - self.t0 > 3.0:
            ex, ey = self.ego_pose[0], self.ego_pose[1]
            if self.ego_anchor_xy is None or math.hypot(ex - self.ego_anchor_xy[0], ey - self.ego_anchor_xy[1]) >= 0.10:
                self.ego_anchor_xy = (ex, ey)
                self.ego_anchor_t = now
            elif now - self.ego_anchor_t > 3.0:
                self.stall_events += 1
                self.abort_reason = f"EGO DEADLOCK (<0.10m move in 3.0s) at t={now-self.t0:.2f}s state={self.state}"
                print(f"[FAIL-FAST] {self.abort_reason}", flush=True)
                self._dump_blackbox(self.abort_reason)
                return
        if now - self.t0 > 2.0:
            if abs(self.ego_pose[2]) < 0.20:
                if self.ego_stall_start is None:
                    self.ego_stall_start = now
                elif now - self.ego_stall_start > 1.5:
                    self.stall_events += 1
                    print(f"[STALL] Ego stuck <0.2 m/s at t={now-self.t0:.2f}s state={self.state}", flush=True)
                    self._dump_blackbox(f"EGO STALL state={self.state}")
                    self.ego_stall_start = now
            else:
                self.ego_stall_start = None

            if abs(self.opp_pose[2]) < 0.20:
                if self.opp_stall_start is None:
                    self.opp_stall_start = now
                elif now - self.opp_stall_start > 1.5:
                    self.stall_events += 1
                    print(f"[STALL] Opp stuck <0.2 m/s at t={now-self.t0:.2f}s", flush=True)
                    self.opp_stall_start = now
            else:
                self.opp_stall_start = None

        # Signed longitudinal gap: negative = ego behind opp, positive = ego ahead of opp
        half = self.track_len / 2.0
        rel_s = (self.ego_s - self.opp_s + half) % self.track_len - half

        if now - self.last_bb_t >= 0.05:
            self.last_bb_t = now
            self.blackbox.append(
                f"t={now-self.t0:5.2f}s {self.state:15s} ego=(s={self.ego_s:5.1f},d={self.ego_d:+.2f},v={self.ego_pose[2]:4.2f}) "
                f"opp=(s={self.opp_s:5.1f},v={self.opp_pose[2]:4.2f}) rel_s={rel_s:+5.2f} dist={dist:4.2f} "
                f"cmd=({self.cmd[0]:4.2f},{self.cmd[1]:+.2f}) ot={self.ot_len:3d} obs={self.obs_summary}"
            )

        if self.pass_phase == "IDLE":
            if -5.0 <= rel_s <= -0.6:
                self.pass_phase = "BEHIND"
                self.pass_min_dist = dist
                self.pass_start_t = now
                self.pass_had_collision = False
        elif self.pass_phase == "BEHIND":
            self.pass_min_dist = min(self.pass_min_dist, dist)
            if -0.6 < rel_s <= 0.6:
                self.pass_phase = "ALONGSIDE"
            elif rel_s < -6.5:
                self.pass_phase = "IDLE"
        elif self.pass_phase == "ALONGSIDE":
            self.pass_min_dist = min(self.pass_min_dist, dist)
            if rel_s > 1.0:
                dt = now - self.pass_start_t
                if not self.pass_had_collision and self.pass_min_dist > 0.42:
                    self.true_passes += 1
                    print(
                        f"[TRUE PASS #{self.true_passes}] t={now-self.t0:.2f}s dur={dt:.2f}s min_dist={self.pass_min_dist:.2f}m",
                        flush=True,
                    )
                else:
                    self.failed_passes += 1
                    print(
                        f"[FAILED PASS] t={now-self.t0:.2f}s coll={self.pass_had_collision} min_dist={self.pass_min_dist:.2f}m",
                        flush=True,
                    )
                    self._dump_blackbox(f"FAILED PASS coll={self.pass_had_collision} min_dist={self.pass_min_dist:.2f}m")
                self.pass_phase = "IDLE"
            elif rel_s < -1.5:
                self.failed_passes += 1
                print(f"[ABORTED PASS] t={now-self.t0:.2f}s fell back behind opp (rel_s={rel_s:.2f}m)", flush=True)
                self.pass_phase = "BEHIND"

    def print_report(self) -> bool:
        passed = (
            self.collisions == 0
            and self.recoveries == 0
            and self.stall_events == 0
            and self.true_passes >= self.min_passes
            and self.failed_passes == 0
            and self.short_overtakes == 0
        )
        print("\n" + "=" * 72)
        print("           GROUND-TRUTH HEAD-TO-HEAD VERIFICATION REPORT")
        print("=" * 72)
        print(f"  Laps Completed      : {self.laps} / {self.target_laps}")
        print(f"  True Geometric Pass : {self.true_passes} / {self.min_passes}  (Failed/Aborted: {self.failed_passes})")
        print(f"  Gym Collisions      : {self.collisions}  (Recoveries: {self.recoveries})")
        print(f"  Min Ego-Opp Dist    : {self.min_opp_dist:.2f} m")
        print(f"  Stall Events (>1.5s): {self.stall_events}")
        print(f"  Short Overtakes     : {self.short_overtakes}  (Total Transitions: {self.transitions})")
        print("-" * 72)
        print(f"  FINAL VERDICT       : {'PASS' if passed else 'FAIL'}")
        print("=" * 72)
        return passed


def main() -> int:
    parser = argparse.ArgumentParser(description="Verify true geometric H2H overtaking.")
    parser.add_argument("--laps", type=int, default=5, help="Max laps to evaluate")
    parser.add_argument("--min-passes", type=int, default=1, help="Minimum true geometric passes required to PASS")
    parser.add_argument("--timeout", type=float, default=60.0, help="Max duration in seconds")
    args = parser.parse_args()

    rclpy.init()
    node = H2HVerifier(target_laps=args.laps, min_passes=args.min_passes, timeout_sec=args.timeout)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            elapsed = time.monotonic() - node.t0
            if (node.laps >= args.laps and node.true_passes >= args.min_passes) or elapsed >= args.timeout or node.abort_reason is not None:
                break
        ok = node.print_report()
        return 0 if ok else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
