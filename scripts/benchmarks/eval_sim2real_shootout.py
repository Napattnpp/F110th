#!/usr/bin/env python3
"""Sim2Real Multi-Track Shootout Judge for Jan-12 Competition Contenders.

Evaluates any controller algorithm (`MAP`, `PP`, `MPPI`, etc.) under both
clean (`realistic:=false`) and harsh ORIN1 Sim2Real (`realistic:=true`,
configurable `sim_mu`) profiles across multiple maps and all 3 competition
formats in realistic LiDAR (`ORACLE=false`) mode:

  1. solo_endurance : Time Trials + N-lap endurance check (long-run drift,
                      0 collisions, 0 ghost frames, mean lap, /drive >= 38 Hz)
  2. static_qual    : Static-Obstacle Qualifying (publishes map-agnostic
                      straight + corner-entry + late-track obstacles to
                      /sim/actors at 2 Hz; verifies 0 collisions & 0 recovery loops)
  3. h2h            : H2H 1v1 (canonical verify_h2h.py + fuzz_overtake_matrix.py)

Reuses canonical verifiers without modifying eval_h2h_scorecard.py.
Outputs a structured JSON report and an apples-to-apples leaderboard table.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import signal
import subprocess
import sys
import time
from collections import defaultdict
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple


REPO_ROOT = Path(__file__).resolve().parents[2]
BENCH_DIR = REPO_ROOT / "scripts" / "benchmarks"
ROS_SETUP = (
    "source /opt/ros/humble/setup.bash && "
    "source out/install/setup.bash"
)

ALL_MODES = ("solo_endurance", "static_qual", "h2h")
ALL_PROFILES = ("clean", "realistic")


@dataclass
class RunResult:
    algo: str
    map_name: str
    profile: str
    mode: str
    score_pct: float
    passed: bool
    collisions: int = 0
    recoveries: int = 0
    mean_lap_s: Optional[float] = None
    drive_hz: Optional[float] = None
    details: Dict = field(default_factory=dict)
    elapsed_s: float = 0.0
    error: Optional[str] = None


def _kill_process_group(proc: Optional[subprocess.Popen]) -> None:
    if proc is None or proc.poll() is not None:
        return
    try:
        pgid = os.getpgid(proc.pid)
    except ProcessLookupError:
        return
    for sig, wait_s in ((signal.SIGINT, 3.0), (signal.SIGTERM, 2.0), (signal.SIGKILL, 1.0)):
        try:
            os.killpg(pgid, sig)
        except ProcessLookupError:
            return
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline:
            if proc.poll() is not None:
                return
            time.sleep(0.1)


def _cleanup_stray_ros_nodes() -> None:
    """Terminate lingering ROS 2 launch/sim nodes without killing this script."""
    patterns = (
        "race_bringup",
        "gym_bridge",
        "state_machine",
        "controller_manager",
        "lib/controller/controller",
        "__node:=controller",
        "spline_planner",
        "frenet_odom_republisher",
        "global_trajectory_publisher",
        "global_parameter_node",
        "sector_tuner",
        "lap_analyser",
        "map_server",
        "lifecycle_manager",
        "robot_state_publisher",
        "foxglove_bridge",
        "joy_combo_node",
        "detect",
        "tracking",
        "opponent_publisher",
        "opp_driver",
    )
    my_pid = os.getpid()
    for pat in patterns:
        res = subprocess.run(
            ["pgrep", "-f", pat],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
        )
        for line in res.stdout.splitlines():
            line = line.strip()
            if not line.isdigit():
                continue
            pid = int(line)
            if pid == my_pid:
                continue
            try:
                os.kill(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
    time.sleep(1.0)


def _ros_env() -> Dict[str, str]:
    env = os.environ.copy()
    if Path("/etc/cyclonedds.xml").exists():
        env["CYCLONEDDS_URI"] = "file:///etc/cyclonedds.xml"
    return env


def _launch_ros_bg(cmd: str, log_path: Path) -> subprocess.Popen:
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log_fh = open(log_path, "w", encoding="utf-8")
    full_cmd = f"{ROS_SETUP} && exec {cmd}"
    proc = subprocess.Popen(
        ["bash", "-c", full_cmd],
        cwd=str(REPO_ROOT),
        stdout=log_fh,
        stderr=subprocess.STDOUT,
        env=_ros_env(),
        start_new_session=True,
    )
    proc._log_fh = log_fh  # type: ignore[attr-defined]
    return proc


def _close_proc(proc: Optional[subprocess.Popen]) -> None:
    if proc is None:
        return
    _kill_process_group(proc)
    fh = getattr(proc, "_log_fh", None)
    if fh is not None:
        try:
            fh.close()
        except Exception:
            pass


def _wait_for_sim_ready(opp: bool, timeout_s: float = 25.0) -> bool:
    check_code = f"""
import sys, time, rclpy
from rclpy.node import Node
from f110_msgs.msg import WpntArray
from nav_msgs.msg import Odometry
from std_msgs.msg import String

rclpy.init()
node = Node("shootout_ready_probe")
got = {{"wp": False, "ego": False, "state": False, "opp": {not opp}}}
node.create_subscription(WpntArray, "/global_waypoints", lambda m: got.__setitem__("wp", len(m.wpnts) > 0), 10)
node.create_subscription(Odometry, "/car_state/odom", lambda m: got.__setitem__("ego", True), 10)
node.create_subscription(String, "/state", lambda m: got.__setitem__("state", True), 10)
if {opp}:
    node.create_subscription(Odometry, "/opp_racecar/odom", lambda m: got.__setitem__("opp", True), 10)

t0 = time.monotonic()
ok = False
while time.monotonic() - t0 < {timeout_s}:
    rclpy.spin_once(node, timeout_sec=0.1)
    if all(got.values()):
        ok = True
        break
node.destroy_node()
rclpy.shutdown()
sys.exit(0 if ok else 1)
"""
    res = subprocess.run(
        ["bash", "-c", f"{ROS_SETUP} && python3 -c {subprocess.list2cmdline([check_code])}"],
        cwd=str(REPO_ROOT),
        env=_ros_env(),
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    return res.returncode == 0


def _measure_drive_hz(duration_s: float = 3.5) -> Tuple[Optional[float], Optional[float]]:
    probe_code = f"""
import json, time, rclpy
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDriveStamped

rclpy.init()
node = Node("shootout_hz_probe")
stamps = []
node.create_subscription(AckermannDriveStamped, "/drive", lambda m: stamps.append(time.monotonic()), 50)
t0 = time.monotonic()
while time.monotonic() - t0 < {duration_s}:
    rclpy.spin_once(node, timeout_sec=0.02)
node.destroy_node()
rclpy.shutdown()
if len(stamps) >= 3:
    dts = [stamps[i] - stamps[i - 1] for i in range(1, len(stamps))]
    hz = (len(stamps) - 1) / max(1e-6, stamps[-1] - stamps[0])
    max_dt_ms = max(dts) * 1000.0
    print("HZ_JSON:" + json.dumps({{"hz": round(hz, 2), "max_dt_ms": round(max_dt_ms, 1), "samples": len(stamps)}}))
else:
    print("HZ_JSON:" + json.dumps({{"hz": 0.0, "max_dt_ms": None, "samples": len(stamps)}}))
"""
    res = subprocess.run(
        ["bash", "-c", f"{ROS_SETUP} && python3 -c {subprocess.list2cmdline([probe_code])}"],
        cwd=str(REPO_ROOT),
        env=_ros_env(),
        capture_output=True,
        text=True,
        timeout=duration_s + 10.0,
    )
    for line in res.stdout.splitlines():
        if line.startswith("HZ_JSON:"):
            data = json.loads(line[len("HZ_JSON:"):])
            return data.get("hz"), data.get("max_dt_ms")
    return None, None


def _run_solo_endurance_probe(target_laps: int, timeout_s: float) -> Dict:
    probe_code = f"""
import json, math, time, numpy as np, rclpy
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDriveStamped
from f110_msgs.msg import ObstacleArray, WpntArray
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String

class EnduranceProbe(Node):
    def __init__(self):
        super().__init__("shootout_endurance_probe")
        self.t0 = time.monotonic()
        self.track_xy = None
        self.track_s = None
        self.track_len = 0.0
        self.prev_s = None
        self.laps = 0
        self.lap_times = []
        self.last_lap_t = self.t0
        self.collisions = 0
        self.prev_coll = False
        self.recoveries = 0
        self.spurious_overtakes = 0
        self.spurious_trailing = 0
        self.ghost_frames = 0
        self.total_obs_frames = 0
        self.last_state = None
        self.ego_anchor_xy = None
        self.ego_anchor_t = self.t0
        self.deadlocked = False
        self.drive_stamps = []

        self.create_subscription(WpntArray, "/global_waypoints", self._wp_cb, 10)
        self.create_subscription(Odometry, "/car_state/odom", self._ego_cb, 10)
        self.create_subscription(String, "/state", self._state_cb, 10)
        self.create_subscription(Bool, "/sim/ego_collision", self._coll_cb, 10)
        self.create_subscription(ObstacleArray, "/perception/obstacles", self._obs_cb, 10)
        self.create_subscription(AckermannDriveStamped, "/drive", self._drive_cb, 50)

    def _wp_cb(self, msg):
        if self.track_xy is not None or not msg.wpnts:
            return
        self.track_xy = np.asarray([(w.x_m, w.y_m) for w in msg.wpnts], dtype=np.float64)
        self.track_s = np.asarray([w.s_m for w in msg.wpnts], dtype=np.float64)
        self.track_len = float(self.track_s[-1] + 0.1)

    def _ego_cb(self, msg):
        x, y = float(msg.pose.pose.position.x), float(msg.pose.pose.position.y)
        now = time.monotonic()
        if now - self.t0 > 3.0:
            if self.ego_anchor_xy is None or math.hypot(x - self.ego_anchor_xy[0], y - self.ego_anchor_xy[1]) >= 0.10:
                self.ego_anchor_xy = (x, y)
                self.ego_anchor_t = now
            elif now - self.ego_anchor_t > 4.0:
                self.deadlocked = True
        if self.track_xy is None or self.track_len <= 1.0:
            return
        d2 = (self.track_xy[:, 0] - x) ** 2 + (self.track_xy[:, 1] - y) ** 2
        s = float(self.track_s[int(np.argmin(d2))])
        if self.prev_s is not None and self.prev_s > 0.75 * self.track_len and s < 0.25 * self.track_len:
            self.laps += 1
            self.lap_times.append(round(now - self.last_lap_t, 3))
            self.last_lap_t = now
        self.prev_s = s

    def _state_cb(self, msg):
        st = msg.data.strip()
        if st != self.last_state:
            if "RECOVERY" in st and (self.last_state is None or "RECOVERY" not in self.last_state):
                self.recoveries += 1
            if st == "OVERTAKE":
                self.spurious_overtakes += 1
            if st == "TRAILING":
                self.spurious_trailing += 1
            self.last_state = st

    def _coll_cb(self, msg):
        if msg.data and not self.prev_coll:
            self.collisions += 1
        self.prev_coll = bool(msg.data)

    def _obs_cb(self, msg):
        self.total_obs_frames += 1
        if len(msg.obstacles) > 0:
            self.ghost_frames += 1

    def _drive_cb(self, msg):
        self.drive_stamps.append(time.monotonic())

rclpy.init()
node = EnduranceProbe()
while rclpy.ok():
    rclpy.spin_once(node, timeout_sec=0.05)
    if node.laps >= {target_laps} or (time.monotonic() - node.t0) >= {timeout_s} or node.deadlocked:
        break

hz = 0.0
max_dt_ms = None
if len(node.drive_stamps) >= 3:
    dts = [node.drive_stamps[i] - node.drive_stamps[i - 1] for i in range(1, len(node.drive_stamps))]
    hz = round((len(node.drive_stamps) - 1) / max(1e-6, node.drive_stamps[-1] - node.drive_stamps[0]), 2)
    max_dt_ms = round(max(dts) * 1000.0, 1)

lt = node.lap_times
first3 = round(sum(lt[:3]) / len(lt[:3]), 3) if lt else None
last3 = round(sum(lt[-3:]) / len(lt[-3:]), 3) if lt else None
drift_s = round(last3 - first3, 3) if (first3 is not None and last3 is not None and len(lt) >= 4) else 0.0

out = {{
    "laps": node.laps,
    "target_laps": {target_laps},
    "lap_times": lt,
    "mean_lap_s": round(sum(lt) / len(lt), 3) if lt else None,
    "first3_mean_s": first3,
    "last3_mean_s": last3,
    "lap_drift_s": drift_s,
    "collisions": node.collisions,
    "recoveries": node.recoveries,
    "spurious_overtakes": node.spurious_overtakes,
    "spurious_trailing": node.spurious_trailing,
    "ghost_frames": node.ghost_frames,
    "total_obs_frames": node.total_obs_frames,
    "deadlocked": node.deadlocked,
    "drive_hz": hz,
    "drive_max_dt_ms": max_dt_ms,
    "elapsed_s": round(time.monotonic() - node.t0, 2),
}}
print("SOLO_ENDURANCE_JSON:" + json.dumps(out), flush=True)
node.destroy_node()
rclpy.shutdown()
"""
    res = subprocess.run(
        ["bash", "-c", f"{ROS_SETUP} && python3 -c {subprocess.list2cmdline([probe_code])}"],
        cwd=str(REPO_ROOT),
        env=_ros_env(),
        capture_output=True,
        text=True,
        timeout=timeout_s + 20.0,
    )
    for line in res.stdout.splitlines():
        if line.startswith("SOLO_ENDURANCE_JSON:"):
            return json.loads(line[len("SOLO_ENDURANCE_JSON:"):])
    raise RuntimeError(f"Endurance probe failed:\n{res.stdout}\n{res.stderr}")


def _run_static_qual_probe(map_name: str, target_laps: int, timeout_s: float) -> Dict:
    """Place 3 map-agnostic static obstacles (straight + corner-entry + late-track)
    via /sim/actors (2 Hz) and evaluate zero-collision, zero-recovery-loop qualifying."""
    probe_code = f"""
import json, math, time, numpy as np, rclpy
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDriveStamped
from f110_msgs.msg import WpntArray
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray

MAP_NAME = {map_name!r}

class StaticQualProbe(Node):
    def __init__(self):
        super().__init__("shootout_static_qual_probe")
        self.t0 = time.monotonic()
        self.wpnts = None
        self.track_xy = None
        self.track_s = None
        self.track_len = 0.0
        self.obstacles = []  # list of dicts {{id, s_m, x, y, yaw, kappa, kind}}
        self.prev_s = None
        self.laps = 0
        self.lap_times = []
        self.last_lap_t = self.t0
        self.collisions = 0
        self.prev_coll = False
        self.recoveries = 0
        self.recovery_times = []
        self.recovery_loops = 0
        self.last_state = None
        self.ego_anchor_xy = None
        self.ego_anchor_t = self.t0
        self.deadlocked = False
        self.drive_stamps = []
        self.last_pub_t = 0.0

        self.pub_actors = self.create_publisher(MarkerArray, "/sim/actors", 10)
        self.create_subscription(WpntArray, "/global_waypoints", self._wp_cb, 10)
        self.create_subscription(Odometry, "/car_state/odom", self._ego_cb, 10)
        self.create_subscription(String, "/state", self._state_cb, 10)
        self.create_subscription(Bool, "/sim/ego_collision", self._coll_cb, 10)
        self.create_subscription(AckermannDriveStamped, "/drive", self._drive_cb, 50)

    def _wp_cb(self, msg):
        if self.wpnts is not None or not msg.wpnts:
            return
        self.wpnts = list(msg.wpnts)
        self.track_xy = np.asarray([(w.x_m, w.y_m) for w in self.wpnts], dtype=np.float64)
        self.track_s = np.asarray([w.s_m for w in self.wpnts], dtype=np.float64)
        self.track_len = float(self.track_s[-1] + 0.1)
        self._select_obstacles()
        self._publish_actors()

    def _select_obstacles(self):
        # Pick 3 well-separated static obstacles on the raceline:
        # 1) Straight (~20-35% of track, lowest |kappa|)
        # 2) Corner-entry / apex (~45-70% of track, highest |kappa| with passable room)
        # 3) Late track (~78-90% of track, lowest |kappa|)
        L = self.track_len
        min_sep = max(5.5, 0.18 * L)

        def pick_in_band(s_lo, s_hi, prefer_high_kappa, existing_s):
            cands = []
            for w in self.wpnts:
                if not (s_lo <= w.s_m <= s_hi):
                    continue
                if any(min(abs(w.s_m - es), L - abs(w.s_m - es)) < min_sep for es in existing_s):
                    continue
                cands.append(w)
            if not cands:
                return None
            if prefer_high_kappa:
                # Corner-entry / moderate-to-high curvature (avoid extreme dead-end hairpins if kappa>1.5)
                cands.sort(key=lambda w: abs(w.kappa_radpm), reverse=True)
            else:
                cands.sort(key=lambda w: abs(w.kappa_radpm))
            return cands[0]

        chosen_s = []
        specs = [
            (1, "straight", 0.20 * L, 0.36 * L, False),
            (2, "corner",   0.46 * L, 0.70 * L, True),
            (3, "late",     0.78 * L, 0.90 * L, False),
        ]
        for oid, kind, lo, hi, high_k in specs:
            w = pick_in_band(lo, hi, high_k, chosen_s)
            if w is not None:
                chosen_s.append(float(w.s_m))
                self.obstacles.append({{
                    "id": oid,
                    "kind": kind,
                    "s_m": round(float(w.s_m), 2),
                    "x": float(w.x_m),
                    "y": float(w.y_m),
                    "yaw": float(w.psi_rad),
                    "kappa": round(float(w.kappa_radpm), 3),
                }})

    def _publish_actors(self, delete_all=False):
        ma = MarkerArray()
        ns = f"sim_studio_obstacles:{{MAP_NAME}}"
        if delete_all:
            m = Marker()
            m.header.frame_id = "map"
            m.ns = ns
            m.id = 0
            m.action = Marker.DELETEALL
            ma.markers.append(m)
            self.pub_actors.publish(ma)
            return
        for obs in self.obstacles:
            m = Marker()
            m.header.frame_id = "map"
            m.ns = ns
            m.id = obs["id"]
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x = obs["x"]
            m.pose.position.y = obs["y"]
            m.pose.position.z = 0.15
            m.pose.orientation.z = math.sin(obs["yaw"] * 0.5)
            m.pose.orientation.w = math.cos(obs["yaw"] * 0.5)
            m.scale.x = 0.50
            m.scale.y = 0.35
            m.scale.z = 0.30
            ma.markers.append(m)
        self.pub_actors.publish(ma)
        self.last_pub_t = time.monotonic()

    def _ego_cb(self, msg):
        x, y = float(msg.pose.pose.position.x), float(msg.pose.pose.position.y)
        now = time.monotonic()
        if now - self.t0 > 3.0:
            if self.ego_anchor_xy is None or math.hypot(x - self.ego_anchor_xy[0], y - self.ego_anchor_xy[1]) >= 0.10:
                self.ego_anchor_xy = (x, y)
                self.ego_anchor_t = now
            elif now - self.ego_anchor_t > 4.5:
                self.deadlocked = True
        if self.track_xy is None or self.track_len <= 1.0:
            return
        d2 = (self.track_xy[:, 0] - x) ** 2 + (self.track_xy[:, 1] - y) ** 2
        s = float(self.track_s[int(np.argmin(d2))])
        if self.prev_s is not None and self.prev_s > 0.75 * self.track_len and s < 0.25 * self.track_len:
            self.laps += 1
            self.lap_times.append(round(now - self.last_lap_t, 3))
            self.last_lap_t = now
        self.prev_s = s

    def _state_cb(self, msg):
        st = msg.data.strip()
        if st != self.last_state:
            if "RECOVERY" in st and (self.last_state is None or "RECOVERY" not in self.last_state):
                now = time.monotonic()
                if self.recovery_times and (now - self.recovery_times[-1]) < 20.0:
                    self.recovery_loops += 1
                self.recovery_times.append(now)
                self.recoveries += 1
            self.last_state = st

    def _coll_cb(self, msg):
        if msg.data and not self.prev_coll:
            self.collisions += 1
        self.prev_coll = bool(msg.data)

    def _drive_cb(self, msg):
        self.drive_stamps.append(time.monotonic())

rclpy.init()
node = StaticQualProbe()
while rclpy.ok():
    rclpy.spin_once(node, timeout_sec=0.05)
    if node.obstacles and (time.monotonic() - node.last_pub_t) >= 0.5:
        node._publish_actors()
    if node.laps >= {target_laps} or (time.monotonic() - node.t0) >= {timeout_s} or node.deadlocked:
        break

node._publish_actors(delete_all=True)
hz = 0.0
if len(node.drive_stamps) >= 3:
    hz = round((len(node.drive_stamps) - 1) / max(1e-6, node.drive_stamps[-1] - node.drive_stamps[0]), 2)

lt = node.lap_times
out = {{
    "laps": node.laps,
    "target_laps": {target_laps},
    "lap_times": lt,
    "mean_lap_s": round(sum(lt) / len(lt), 3) if lt else None,
    "collisions": node.collisions,
    "recoveries": node.recoveries,
    "recovery_loops": node.recovery_loops,
    "deadlocked": node.deadlocked,
    "drive_hz": hz,
    "obstacles": node.obstacles,
    "elapsed_s": round(time.monotonic() - node.t0, 2),
}}
print("STATIC_QUAL_JSON:" + json.dumps(out), flush=True)
node.destroy_node()
rclpy.shutdown()
"""
    res = subprocess.run(
        ["bash", "-c", f"{ROS_SETUP} && python3 -c {subprocess.list2cmdline([probe_code])}"],
        cwd=str(REPO_ROOT),
        env=_ros_env(),
        capture_output=True,
        text=True,
        timeout=timeout_s + 20.0,
    )
    for line in res.stdout.splitlines():
        if line.startswith("STATIC_QUAL_JSON:"):
            return json.loads(line[len("STATIC_QUAL_JSON:"):])
    raise RuntimeError(f"Static qual probe failed:\n{res.stdout}\n{res.stderr}")


def _parse_verify_h2h(stdout: str, returncode: int) -> Dict:
    def _int(pattern: str, default: int = 0) -> int:
        m = re.search(pattern, stdout)
        return int(m.group(1)) if m else default

    def _float(pattern: str, default: float = 0.0) -> float:
        m = re.search(pattern, stdout)
        return float(m.group(1)) if m else default

    verdict_m = re.search(r"FINAL VERDICT\s*:\s*(PASS|FAIL)", stdout)
    verdict = verdict_m.group(1) if verdict_m else ("PASS" if returncode == 0 else "FAIL")
    return {
        "verdict": verdict,
        "passed": verdict == "PASS" and returncode == 0,
        "laps": _int(r"Laps Completed\s*:\s*(\d+)"),
        "true_passes": _int(r"True Geometric Pass\s*:\s*(\d+)"),
        "collisions": _int(r"Gym Collisions\s*:\s*(\d+)"),
        "recoveries": _int(r"Recoveries:\s*(\d+)"),
        "min_opp_dist_m": _float(r"Min Ego-Opp Dist\s*:\s*([0-9.]+)"),
        "stalls": _int(r"Stall Events.*:\s*(\d+)"),
        "short_overtakes": _int(r"Short Overtakes\s*:\s*(\d+)"),
    }


def _parse_fuzz_matrix(stdout: str) -> Dict:
    total_m = re.search(r"Total\s*:\s*(\d+)/(\d+)\s+passed", stdout)
    str_m = re.search(r"Straights\s*:\s*(\d+)/(\d+)\s+passed", stdout)
    trn_m = re.search(r"Turns\s*:\s*(\d+)/(\d+)\s+passed", stdout)
    passed = int(total_m.group(1)) if total_m else 0
    total = int(total_m.group(2)) if total_m else 0

    layers: Dict[str, int] = {}
    for line in stdout.splitlines():
        if "[FAIL]" in line and "|" in line:
            rhs = line.split("|", 1)[1].strip()
            layer = rhs.split("(", 1)[0].strip()
            layers[layer] = layers.get(layer, 0) + 1

    return {
        "passed": passed,
        "total": total,
        "pass_rate_pct": round(100.0 * passed / total, 1) if total > 0 else 0.0,
        "straights_passed": int(str_m.group(1)) if str_m else 0,
        "straights_total": int(str_m.group(2)) if str_m else 0,
        "turns_passed": int(trn_m.group(1)) if trn_m else 0,
        "turns_total": int(trn_m.group(2)) if trn_m else 0,
        "failure_layers": layers,
    }


def _score_solo_endurance(m: Dict) -> Tuple[float, bool]:
    score = 100.0
    score -= 40.0 * m["collisions"]
    score -= 25.0 * m["recoveries"]
    if m["deadlocked"]:
        score = 0.0
    lap_ratio = min(1.0, m["laps"] / max(1, m["target_laps"]))
    score *= lap_ratio
    score -= 20.0 * m["spurious_overtakes"]
    score -= 10.0 * m["spurious_trailing"]
    if m["total_obs_frames"] > 0:
        score -= 30.0 * (m["ghost_frames"] / m["total_obs_frames"])
    if (m.get("drive_hz") or 0.0) < 38.0:
        score -= 15.0
    score = max(0.0, round(score, 1))
    passed = (
        m["collisions"] == 0
        and m["recoveries"] == 0
        and not m["deadlocked"]
        and m["laps"] >= m["target_laps"]
        and m["spurious_overtakes"] == 0
        and (m.get("drive_hz") or 0.0) >= 38.0
    )
    return score, passed


def _score_static_qual(m: Dict) -> Tuple[float, bool]:
    score = 100.0
    score -= 35.0 * m["collisions"]
    score -= 20.0 * m["recoveries"]
    score -= 15.0 * m["recovery_loops"]
    if m["deadlocked"]:
        score = 0.0
    lap_ratio = min(1.0, m["laps"] / max(1, m["target_laps"]))
    score *= lap_ratio
    score = max(0.0, round(score, 1))
    passed = (
        m["collisions"] == 0
        and m["recoveries"] == 0
        and m["recovery_loops"] == 0
        and not m["deadlocked"]
        and m["laps"] >= m["target_laps"]
    )
    return score, passed


def _score_h2h(verify: Dict, fuzz: Dict) -> Tuple[float, bool]:
    if verify["passed"]:
        verify_pts = 40.0
    elif verify["collisions"] == 0 and verify["recoveries"] == 0 and verify["stalls"] == 0:
        verify_pts = 15.0 if verify["true_passes"] > 0 else 5.0
    else:
        verify_pts = 0.0
    fuzz_pts = 0.60 * fuzz["pass_rate_pct"]
    score = round(verify_pts + fuzz_pts, 1)
    passed = verify["passed"] and fuzz["total"] > 0 and fuzz["passed"] == fuzz["total"]
    return score, passed


def run_entry(
    algo: str,
    map_name: str,
    profile: str,
    mode: str,
    args: argparse.Namespace,
    log_dir: Path,
) -> RunResult:
    opp = mode == "h2h"
    num_agent = 2 if opp else 1
    realistic_str = "true" if profile == "realistic" else "false"
    t0 = time.monotonic()
    tag = f"{algo}_{map_name}_{profile}_{mode}"

    print(f"\n{'=' * 76}", flush=True)
    print(f"[SHOOTOUT] algo={algo} map={map_name} profile={profile} mode={mode} (ORACLE=false)", flush=True)
    print(f"{'=' * 76}", flush=True)

    _cleanup_stray_ros_nodes()
    base_proc = None
    h2h_proc = None
    try:
        extra_base = f" realistic:={realistic_str}"
        if profile == "realistic":
            if getattr(args, "sim_preset", None):
                extra_base += f" sim_preset:={args.sim_preset.lower()}"
            if args.sim_mu is not None:
                extra_base += f" sim_mu:={args.sim_mu}"
            if args.sim_seed is not None:
                extra_base += f" sim_seed:={args.sim_seed}"
        base_cmd = (
            f"ros2 launch race_bringup base_launch.py sim:=true "
            f"map_name:={map_name} trajectory_type:={args.traj} "
            f"num_agent:={num_agent} oracle:=false{extra_base}"
        )
        h2h_cmd = (
            f"ros2 launch race_bringup head_to_head_launch.py "
            f"sim:=true oracle:=false ctrl_algo:={algo}"
        )
        base_proc = _launch_ros_bg(base_cmd, log_dir / f"{tag}_base.log")
        time.sleep(3.5)
        h2h_proc = _launch_ros_bg(h2h_cmd, log_dir / f"{tag}_h2h.log")

        if not _wait_for_sim_ready(opp=opp, timeout_s=25.0):
            return RunResult(
                algo=algo, map_name=map_name, profile=profile, mode=mode,
                score_pct=0.0, passed=False, elapsed_s=round(time.monotonic() - t0, 1),
                error="Simulation topics did not become ready within 25s.",
            )
        time.sleep(2.0)

        if mode == "solo_endurance":
            timeout_s = max(60.0, args.solo_laps * 16.0)
            m = _run_solo_endurance_probe(target_laps=args.solo_laps, timeout_s=timeout_s)
            score, ok = _score_solo_endurance(m)
            print(
                f"  -> SoloEndurance: laps={m['laps']}/{m['target_laps']}, "
                f"mean_lap={m['mean_lap_s']}s (drift={m['lap_drift_s']:+.3f}s), "
                f"coll={m['collisions']}, rec={m['recoveries']}, "
                f"ghost={m['ghost_frames']}/{m['total_obs_frames']}, "
                f"hz={m['drive_hz']} => {score:.1f}% ({'PASS' if ok else 'FAIL'})",
                flush=True,
            )
            return RunResult(
                algo=algo, map_name=map_name, profile=profile, mode=mode,
                score_pct=score, passed=ok,
                collisions=m["collisions"], recoveries=m["recoveries"],
                mean_lap_s=m["mean_lap_s"], drive_hz=m["drive_hz"],
                details=m, elapsed_s=round(time.monotonic() - t0, 1),
            )

        if mode == "static_qual":
            timeout_s = max(55.0, args.qual_laps * 22.0)
            m = _run_static_qual_probe(map_name=map_name, target_laps=args.qual_laps, timeout_s=timeout_s)
            score, ok = _score_static_qual(m)
            print(
                f"  -> StaticQual: laps={m['laps']}/{m['target_laps']}, "
                f"mean_lap={m['mean_lap_s']}s, coll={m['collisions']}, "
                f"rec={m['recoveries']} (loops={m['recovery_loops']}), "
                f"obs={len(m['obstacles'])}, hz={m['drive_hz']} => {score:.1f}% ({'PASS' if ok else 'FAIL'})",
                flush=True,
            )
            return RunResult(
                algo=algo, map_name=map_name, profile=profile, mode=mode,
                score_pct=score, passed=ok,
                collisions=m["collisions"], recoveries=m["recoveries"],
                mean_lap_s=m["mean_lap_s"], drive_hz=m["drive_hz"],
                details=m, elapsed_s=round(time.monotonic() - t0, 1),
            )

        # H2H 1v1 mode
        hz, max_dt_ms = _measure_drive_hz(duration_s=3.5)
        env = _ros_env()
        v_cmd = (
            f"{ROS_SETUP} && python3 {BENCH_DIR / 'verify_h2h.py'} "
            f"--laps {args.h2h_laps} --min-passes 1 --timeout {args.h2h_timeout}"
        )
        v_res = subprocess.run(
            ["bash", "-c", v_cmd], cwd=str(REPO_ROOT), env=env,
            capture_output=True, text=True, timeout=args.h2h_timeout + 25.0,
        )
        (log_dir / f"{tag}_verify_h2h.log").write_text(v_res.stdout + "\n" + v_res.stderr, encoding="utf-8")
        v_info = _parse_verify_h2h(v_res.stdout, v_res.returncode)

        f_cmd = (
            f"{ROS_SETUP} && python3 {BENCH_DIR / 'fuzz_overtake_matrix.py'} "
            f"--cases {args.fuzz_cases} --gap {args.fuzz_gap} --timeout {args.fuzz_timeout}"
        )
        f_res = subprocess.run(
            ["bash", "-c", f_cmd], cwd=str(REPO_ROOT), env=env,
            capture_output=True, text=True, timeout=args.fuzz_cases * (args.fuzz_timeout + 3.0) + 30.0,
        )
        (log_dir / f"{tag}_fuzz_h2h.log").write_text(f_res.stdout + "\n" + f_res.stderr, encoding="utf-8")
        f_info = _parse_fuzz_matrix(f_res.stdout)

        score, ok = _score_h2h(v_info, f_info)
        print(
            f"  -> H2H: verify={v_info['verdict']} (passes={v_info['true_passes']}, "
            f"coll={v_info['collisions']}, rec={v_info['recoveries']}, min_d={v_info['min_opp_dist_m']:.2f}m) | "
            f"fuzz={f_info['passed']}/{f_info['total']} ({f_info['pass_rate_pct']:.1f}%) | "
            f"hz={hz} => {score:.1f}% ({'PASS' if ok else 'FAIL'})",
            flush=True,
        )
        return RunResult(
            algo=algo, map_name=map_name, profile=profile, mode=mode,
            score_pct=score, passed=ok,
            collisions=v_info["collisions"], recoveries=v_info["recoveries"],
            drive_hz=hz,
            details={"verify_h2h": v_info, "fuzz_h2h": f_info, "drive_max_dt_ms": max_dt_ms},
            elapsed_s=round(time.monotonic() - t0, 1),
        )
    except Exception as exc:
        return RunResult(
            algo=algo, map_name=map_name, profile=profile, mode=mode,
            score_pct=0.0, passed=False, elapsed_s=round(time.monotonic() - t0, 1),
            error=f"{type(exc).__name__}: {exc}",
        )
    finally:
        _close_proc(h2h_proc)
        _close_proc(base_proc)
        _cleanup_stray_ros_nodes()


def _print_summary(results: List[RunResult], out_path: Path) -> None:
    print(f"\n{'=' * 96}")
    print("  SIM2REAL MULTI-TRACK SHOOTOUT SCORECARD (ORACLE=false)")
    print(f"{'=' * 96}")
    print(f"  {'ALGO':<6} {'MAP':<16} {'PROFILE':<10} {'MODE':<15} {'SCORE':>6} {'STAT':<5} {'COLL':>4} {'REC':>4} {'LAP_S':>7} {'HZ':>6}")
    print(f"{'-' * 96}")
    for r in results:
        lap_str = f"{r.mean_lap_s:.2f}s" if r.mean_lap_s is not None else "-"
        hz_str = f"{r.drive_hz:.1f}" if r.drive_hz is not None else "-"
        stat = "PASS" if r.passed else ("ERR" if r.error else "FAIL")
        print(
            f"  {r.algo:<6} {r.map_name:<16} {r.profile:<10} {r.mode:<15} "
            f"{r.score_pct:5.1f}% {stat:<5} {r.collisions:4d} {r.recoveries:4d} {lap_str:>7} {hz_str:>6}"
        )

    print(f"\n{'=' * 96}")
    print("  CONTENDER LEADERBOARD (Grouped by ALGO x PROFILE)")
    print(f"{'=' * 96}")
    groups: Dict[Tuple[str, str], List[RunResult]] = defaultdict(list)
    for r in results:
        groups[(r.algo, r.profile)].append(r)

    print(f"  {'ALGO':<6} {'PROFILE':<10} {'COMPOSITE':>10} {'SOLO_END':>9} {'STAT_QUAL':>10} {'H2H':>8} {'COLL':>5} {'AVG_HZ':>7}")
    print(f"{'-' * 96}")
    for (algo, profile), items in sorted(groups.items()):
        comp = sum(x.score_pct for x in items) / max(1, len(items))
        def _avg(mname: str) -> str:
            sub = [x.score_pct for x in items if x.mode == mname]
            return f"{sum(sub)/len(sub):5.1f}%" if sub else "   -  "
        coll = sum(x.collisions for x in items)
        hzs = [x.drive_hz for x in items if x.drive_hz is not None and x.drive_hz > 0]
        hz_s = f"{sum(hzs)/len(hzs):.1f}" if hzs else "-"
        print(
            f"  {algo:<6} {profile:<10} {comp:9.1f}% {_avg('solo_endurance'):>9} "
            f"{_avg('static_qual'):>10} {_avg('h2h'):>8} {coll:5d} {hz_s:>7}"
        )
    print(f"{'-' * 96}")
    print(f"  JSON Report: {out_path}")
    print(f"{'=' * 96}\n")


def main() -> int:
    parser = argparse.ArgumentParser(description="Sim2Real Multi-Track Shootout Judge")
    parser.add_argument("--algos", default="MAP,MPPI", help="Comma-separated ctrl_algo list (e.g. MAP,MPPI,PP)")
    parser.add_argument("--maps", default="ifac_roboracer,track4", help="Comma-separated map list")
    parser.add_argument("--profiles", default="clean,realistic", help="Comma-separated profiles: clean,realistic")
    parser.add_argument("--modes", default=",".join(ALL_MODES), help="Comma-separated modes: solo_endurance,static_qual,h2h")
    parser.add_argument("--traj", default="minimum_curvature", help="Trajectory type")
    parser.add_argument("--sim-preset", default=None, help="Digital-twin preset for realistic profile: slippery,medium,grippy")
    parser.add_argument("--sim-mu", type=float, default=None, help="Optional tire friction mu override for realistic profile")
    parser.add_argument("--sim-seed", type=int, default=42, help="Deterministic seed for realistic noise")
    parser.add_argument("--solo-laps", type=int, default=10, help="Laps for solo_endurance mode")
    parser.add_argument("--qual-laps", type=int, default=3, help="Laps for static_qual mode")
    parser.add_argument("--h2h-laps", type=int, default=3, help="Laps for h2h verify_h2h")
    parser.add_argument("--h2h-timeout", type=float, default=45.0, help="Timeout for verify_h2h")
    parser.add_argument("--fuzz-cases", type=int, default=12, help="Cases for fuzz_overtake_matrix")
    parser.add_argument("--fuzz-gap", type=float, default=2.2, help="Gap for fuzz_overtake_matrix")
    parser.add_argument("--fuzz-timeout", type=float, default=8.0, help="Per-case timeout for fuzz")
    parser.add_argument("--out", default="out/eval_sim2real_shootout.json", help="Output JSON path")
    args = parser.parse_args()

    algos = [a.strip() for a in args.algos.split(",") if a.strip()]
    maps = [m.strip() for m in args.maps.split(",") if m.strip()]
    profiles = [p.strip() for p in args.profiles.split(",") if p.strip()]
    modes = [m.strip() for m in args.modes.split(",") if m.strip()]

    for p in profiles:
        if p not in ALL_PROFILES:
            print(f"Unknown profile '{p}'. Valid: {ALL_PROFILES}", file=sys.stderr)
            return 2
    for m in modes:
        if m not in ALL_MODES:
            print(f"Unknown mode '{m}'. Valid: {ALL_MODES}", file=sys.stderr)
            return 2

    log_dir = REPO_ROOT / "out" / "eval_shootout_logs"
    log_dir.mkdir(parents=True, exist_ok=True)

    results: List[RunResult] = []
    for algo in algos:
        for profile in profiles:
            for map_name in maps:
                for mode in modes:
                    results.append(run_entry(algo, map_name, profile, mode, args, log_dir))

    out_path = Path(args.out)
    if not out_path.is_absolute():
        out_path = REPO_ROOT / out_path
    out_path.parent.mkdir(parents=True, exist_ok=True)

    report = {
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "config": {
            "algos": algos,
            "maps": maps,
            "profiles": profiles,
            "modes": modes,
            "traj": args.traj,
            "sim_mu": args.sim_mu,
            "sim_seed": args.sim_seed,
            "solo_laps": args.solo_laps,
            "qual_laps": args.qual_laps,
            "h2h_laps": args.h2h_laps,
            "fuzz_cases": args.fuzz_cases,
        },
        "results": [asdict(r) for r in results],
    }
    out_path.write_text(json.dumps(report, indent=2), encoding="utf-8")
    _print_summary(results, out_path)
    return 0 if all(r.passed for r in results) else 1


if __name__ == "__main__":
    sys.exit(main())
