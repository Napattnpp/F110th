#!/usr/bin/env python3
"""Unified Headless H2H & Solo Evaluation Scorecard (0-100%).

Orchestrates isolated headless ROS 2 simulation runs across up to 4 modes:
  1. solo_oracle (OPP=false, ORACLE=true)  — baseline solo lap discipline
  2. solo_sensor (OPP=false, ORACLE=false) — solo LiDAR ghost-obstacle check
  3. h2h_oracle  (OPP=true,  ORACLE=true)  — planner/controller isolated H2H
  4. h2h_sensor  (OPP=true,  ORACLE=false) — full end-to-end LiDAR H2H

Wraps canonical scripts (`verify_h2h.py` and `fuzz_overtake_matrix.py`) so
there is a single source of truth for geometric pass and collision checks.
Outputs a human-readable scorecard table and machine-readable JSON report.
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
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple


REPO_ROOT = Path(__file__).resolve().parents[2]
BENCH_DIR = REPO_ROOT / "scripts" / "benchmarks"
ROS_SETUP = (
    "source /opt/ros/humble/setup.bash && "
    "source out/install/setup.bash"
)

ALL_CELLS = ("solo_oracle", "solo_sensor", "h2h_oracle", "h2h_sensor")


@dataclass
class CellResult:
    cell: str
    opp: bool
    oracle: bool
    score_pct: float
    passed: bool
    details: Dict = field(default_factory=dict)
    failure_layers: Dict[str, int] = field(default_factory=dict)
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
    """Ensure no lingering ROS 2 launch/sim nodes bleed across isolated cells."""
    patterns = (
        "race_bringup",
        "gym_bridge",
        "state_machine",
        "controller_manager",
        "spline_planner",
        "frenet_odom_republisher",
        "detect",
        "tracking",
        "opponent_publisher",
    )
    for pat in patterns:
        subprocess.run(["pkill", "-9", "-f", pat], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(1.0)


def _launch_ros_bg(cmd: str, log_path: Path) -> subprocess.Popen:
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log_fh = open(log_path, "w", encoding="utf-8")
    full_cmd = f"{ROS_SETUP} && exec {cmd}"
    env = os.environ.copy()
    if Path("/etc/cyclonedds.xml").exists():
        env["CYCLONEDDS_URI"] = "file:///etc/cyclonedds.xml"
    proc = subprocess.Popen(
        ["bash", "-c", full_cmd],
        cwd=str(REPO_ROOT),
        stdout=log_fh,
        stderr=subprocess.STDOUT,
        env=env,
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
    """Wait until /global_waypoints, /car_state/odom, /state (and /opp_racecar/odom if opp) are active."""
    check_code = f"""
import sys, time, rclpy
from rclpy.node import Node
from f110_msgs.msg import WpntArray
from nav_msgs.msg import Odometry
from std_msgs.msg import String

rclpy.init()
node = Node("scorecard_ready_probe")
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
    env = os.environ.copy()
    if Path("/etc/cyclonedds.xml").exists():
        env["CYCLONEDDS_URI"] = "file:///etc/cyclonedds.xml"
    res = subprocess.run(
        ["bash", "-c", f"{ROS_SETUP} && python3 -c {subprocess.list2cmdline([check_code])}"],
        cwd=str(REPO_ROOT),
        env=env,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    return res.returncode == 0


def _run_solo_probe(target_laps: int, timeout_s: float) -> Dict:
    """Run an inline solo ROS 2 evaluator measuring laps, collisions, recoveries, and ghost obstacles."""
    probe_code = f"""
import json, math, sys, time, numpy as np, rclpy
from rclpy.node import Node
from f110_msgs.msg import ObstacleArray, WpntArray
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String

class SoloProbe(Node):
    def __init__(self):
        super().__init__("scorecard_solo_probe")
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

        self.create_subscription(WpntArray, "/global_waypoints", self._wp_cb, 10)
        self.create_subscription(Odometry, "/car_state/odom", self._ego_cb, 10)
        self.create_subscription(String, "/state", self._state_cb, 10)
        self.create_subscription(Bool, "/sim/ego_collision", self._coll_cb, 10)
        self.create_subscription(ObstacleArray, "/perception/obstacles", self._obs_cb, 10)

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
            elif now - self.ego_anchor_t > 3.5:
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

rclpy.init()
node = SoloProbe()
while rclpy.ok():
    rclpy.spin_once(node, timeout_sec=0.05)
    if node.laps >= {target_laps} or (time.monotonic() - node.t0) >= {timeout_s} or node.deadlocked:
        break

out = {{
    "laps": node.laps,
    "target_laps": {target_laps},
    "lap_times": node.lap_times,
    "mean_lap_s": round(sum(node.lap_times) / len(node.lap_times), 3) if node.lap_times else None,
    "collisions": node.collisions,
    "recoveries": node.recoveries,
    "spurious_overtakes": node.spurious_overtakes,
    "spurious_trailing": node.spurious_trailing,
    "ghost_frames": node.ghost_frames,
    "total_obs_frames": node.total_obs_frames,
    "deadlocked": node.deadlocked,
}}
print("SOLO_JSON:" + json.dumps(out), flush=True)
node.destroy_node()
rclpy.shutdown()
"""
    env = os.environ.copy()
    if Path("/etc/cyclonedds.xml").exists():
        env["CYCLONEDDS_URI"] = "file:///etc/cyclonedds.xml"
    res = subprocess.run(
        ["bash", "-c", f"{ROS_SETUP} && python3 -c {subprocess.list2cmdline([probe_code])}"],
        cwd=str(REPO_ROOT),
        env=env,
        capture_output=True,
        text=True,
        timeout=timeout_s + 20.0,
    )
    for line in res.stdout.splitlines():
        if line.startswith("SOLO_JSON:"):
            return json.loads(line[len("SOLO_JSON:"):])
    raise RuntimeError(f"Solo probe failed (rc={res.returncode}): {res.stderr[-400:]}")


def _parse_verify_h2h(output: str, returncode: int) -> Dict:
    def _m(pattern: str, default=None):
        m = re.search(pattern, output)
        return m.group(1) if m else default

    laps = int(_m(r"Laps Completed\s*:\s*(\d+)", 0))
    true_passes = int(_m(r"True Geometric Pass\s*:\s*(\d+)", 0))
    failed_passes = int(_m(r"Failed/Aborted:\s*(\d+)", 0))
    collisions = int(_m(r"Gym Collisions\s*:\s*(\d+)", 0))
    recoveries = int(_m(r"Recoveries:\s*(\d+)", 0))
    min_dist_s = _m(r"Min Ego-Opp Dist\s*:\s*([0-9.]+)", "999.0")
    stalls = int(_m(r"Stall Events.*:\s*(\d+)", 0))
    short_ot = int(_m(r"Short Overtakes\s*:\s*(\d+)", 0))
    verdict = _m(r"FINAL VERDICT\s*:\s*(PASS|FAIL)", "FAIL")
    return {
        "verdict": verdict,
        "passed": returncode == 0 and verdict == "PASS",
        "laps": laps,
        "true_passes": true_passes,
        "failed_passes": failed_passes,
        "collisions": collisions,
        "recoveries": recoveries,
        "min_opp_dist_m": float(min_dist_s),
        "stalls": stalls,
        "short_overtakes": short_ot,
    }


def _parse_fuzz_matrix(output: str) -> Tuple[Dict, Dict[str, int]]:
    total_m = re.search(r"Total\s*:\s*(\d+)/(\d+)\s+passed", output)
    str_m = re.search(r"Straights:\s*(\d+)/(\d+)\s+passed", output)
    turn_m = re.search(r"Turns\s*:\s*(\d+)/(\d+)\s+passed", output)
    passed = int(total_m.group(1)) if total_m else 0
    total = int(total_m.group(2)) if total_m else 0

    layers: Dict[str, int] = {}
    cases_failed: List[str] = []
    for line in output.splitlines():
        if "[FAIL]" in line:
            cases_failed.append(line.strip())
            parts = line.split("|")
            if len(parts) >= 2:
                raw_layer = parts[-1].strip().split("(")[0].strip()
                layers[raw_layer] = layers.get(raw_layer, 0) + 1

    summary = {
        "passed": passed,
        "total": total,
        "pass_rate_pct": round(100.0 * passed / total, 1) if total > 0 else 0.0,
        "straights": f"{str_m.group(1)}/{str_m.group(2)}" if str_m else "n/a",
        "turns": f"{turn_m.group(1)}/{turn_m.group(2)}" if turn_m else "n/a",
        "failed_cases": cases_failed,
    }
    return summary, layers


def _score_solo(metrics: Dict) -> Tuple[float, bool]:
    if metrics["collisions"] > 0 or metrics["recoveries"] > 0 or metrics["deadlocked"] or metrics["laps"] < 1:
        return 0.0, False
    score = 100.0
    lap_ratio = min(1.0, metrics["laps"] / max(1, metrics["target_laps"]))
    score *= lap_ratio
    score -= 25.0 * metrics["spurious_overtakes"]
    score -= 10.0 * metrics["spurious_trailing"]
    if metrics["total_obs_frames"] > 0:
        ghost_rate = metrics["ghost_frames"] / metrics["total_obs_frames"]
        score -= 30.0 * ghost_rate
    score = max(0.0, round(score, 1))
    passed = (
        metrics["collisions"] == 0
        and metrics["recoveries"] == 0
        and not metrics["deadlocked"]
        and metrics["laps"] >= metrics["target_laps"]
        and metrics["spurious_overtakes"] == 0
    )
    return score, passed


def _score_h2h(verify: Dict, fuzz: Dict) -> Tuple[float, bool]:
    # 40% verify_h2h + 60% fuzz_overtake_matrix
    if verify["passed"]:
        verify_pts = 40.0
    elif verify["collisions"] == 0 and verify["recoveries"] == 0 and verify["stalls"] == 0:
        # Partial credit if safe (zero crash/stall) even if pass count or short_overtake missed
        verify_pts = 15.0 if verify["true_passes"] > 0 else 5.0
    else:
        verify_pts = 0.0

    fuzz_pts = 0.60 * fuzz["pass_rate_pct"]
    score = round(verify_pts + fuzz_pts, 1)
    passed = verify["passed"] and fuzz["total"] > 0 and fuzz["passed"] == fuzz["total"]
    return score, passed


def run_cell(
    cell: str,
    map_name: str,
    traj: str,
    solo_laps: int,
    solo_timeout: float,
    h2h_laps: int,
    h2h_timeout: float,
    fuzz_cases: int,
    fuzz_gap: float,
    fuzz_timeout: float,
    log_dir: Path,
) -> CellResult:
    opp = cell.startswith("h2h_")
    oracle = cell.endswith("_oracle")
    num_agent = 2 if opp else 1
    oracle_str = "true" if oracle else "false"
    t0 = time.monotonic()

    print(f"\n{'=' * 72}", flush=True)
    print(f"[CELL] {cell}  (map={map_name}, traj={traj}, OPP={opp}, ORACLE={oracle})", flush=True)
    print(f"{'=' * 72}", flush=True)

    _cleanup_stray_ros_nodes()
    base_proc = None
    h2h_proc = None
    try:
        base_cmd = (
            f"ros2 launch race_bringup base_launch.py sim:=true "
            f"map_name:={map_name} trajectory_type:={traj} "
            f"num_agent:={num_agent} oracle:={oracle_str}"
        )
        h2h_cmd = (
            f"ros2 launch race_bringup head_to_head_launch.py "
            f"sim:=true oracle:={oracle_str}"
        )
        base_proc = _launch_ros_bg(base_cmd, log_dir / f"{cell}_base.log")
        time.sleep(3.5)
        h2h_proc = _launch_ros_bg(h2h_cmd, log_dir / f"{cell}_h2h.log")

        if not _wait_for_sim_ready(opp=opp, timeout_s=25.0):
            return CellResult(
                cell=cell, opp=opp, oracle=oracle, score_pct=0.0, passed=False,
                elapsed_s=round(time.monotonic() - t0, 1),
                error="Simulation topics did not become ready within 25s (check logs).",
            )
        # Allow 2s warmup after topics appear
        time.sleep(2.0)

        env = os.environ.copy()
        if Path("/etc/cyclonedds.xml").exists():
            env["CYCLONEDDS_URI"] = "file:///etc/cyclonedds.xml"

        if not opp:
            solo = _run_solo_probe(target_laps=solo_laps, timeout_s=solo_timeout)
            score, ok = _score_solo(solo)
            print(
                f"  -> Solo: laps={solo['laps']}/{solo['target_laps']}, "
                f"mean_lap={solo['mean_lap_s']}s, coll={solo['collisions']}, "
                f"rec={solo['recoveries']}, spurious_ot={solo['spurious_overtakes']}, "
                f"ghost_frames={solo['ghost_frames']}/{solo['total_obs_frames']} "
                f"=> SCORE: {score:.1f}%",
                flush=True,
            )
            return CellResult(
                cell=cell, opp=opp, oracle=oracle, score_pct=score, passed=ok,
                details={"solo": solo}, elapsed_s=round(time.monotonic() - t0, 1),
            )

        # H2H cell: 1) verify_h2h.py  2) fuzz_overtake_matrix.py
        print(f"  [1/2] Running verify_h2h (laps={h2h_laps}, timeout={h2h_timeout}s)...", flush=True)
        v_cmd = (
            f"{ROS_SETUP} && python3 {BENCH_DIR / 'verify_h2h.py'} "
            f"--laps {h2h_laps} --min-passes 1 --timeout {h2h_timeout}"
        )
        v_res = subprocess.run(
            ["bash", "-c", v_cmd], cwd=str(REPO_ROOT), env=env,
            capture_output=True, text=True, timeout=h2h_timeout + 25.0,
        )
        (log_dir / f"{cell}_verify_h2h.log").write_text(v_res.stdout + "\n" + v_res.stderr, encoding="utf-8")
        verify_info = _parse_verify_h2h(v_res.stdout, v_res.returncode)
        print(
            f"        verify_h2h: {verify_info['verdict']} "
            f"(passes={verify_info['true_passes']}, coll={verify_info['collisions']}, "
            f"rec={verify_info['recoveries']}, stalls={verify_info['stalls']}, "
            f"min_d={verify_info['min_opp_dist_m']:.2f}m)",
            flush=True,
        )

        print(f"  [2/2] Running fuzz_overtake_matrix (cases={fuzz_cases}, gap={fuzz_gap}m, timeout={fuzz_timeout}s)...", flush=True)
        f_cmd = (
            f"{ROS_SETUP} && python3 {BENCH_DIR / 'fuzz_overtake_matrix.py'} "
            f"--cases {fuzz_cases} --gap {fuzz_gap} --timeout {fuzz_timeout}"
        )
        f_res = subprocess.run(
            ["bash", "-c", f_cmd], cwd=str(REPO_ROOT), env=env,
            capture_output=True, text=True, timeout=fuzz_cases * (fuzz_timeout + 3.0) + 30.0,
        )
        (log_dir / f"{cell}_fuzz_h2h.log").write_text(f_res.stdout + "\n" + f_res.stderr, encoding="utf-8")
        fuzz_info, layers = _parse_fuzz_matrix(f_res.stdout)
        print(
            f"        fuzz_h2h  : {fuzz_info['passed']}/{fuzz_info['total']} "
            f"({fuzz_info['pass_rate_pct']}%) | straights={fuzz_info['straights']} "
            f"turns={fuzz_info['turns']} | layers={layers}",
            flush=True,
        )

        score, ok = _score_h2h(verify_info, fuzz_info)
        print(f"  => CELL SCORE: {score:.1f}% ({'PASS' if ok else 'FAIL'})", flush=True)
        return CellResult(
            cell=cell, opp=opp, oracle=oracle, score_pct=score, passed=ok,
            details={"verify_h2h": verify_info, "fuzz_h2h": fuzz_info},
            failure_layers=layers,
            elapsed_s=round(time.monotonic() - t0, 1),
        )
    except Exception as exc:
        return CellResult(
            cell=cell, opp=opp, oracle=oracle, score_pct=0.0, passed=False,
            elapsed_s=round(time.monotonic() - t0, 1), error=str(exc),
        )
    finally:
        _close_proc(h2h_proc)
        _close_proc(base_proc)
        _cleanup_stray_ros_nodes()


def main() -> int:
    parser = argparse.ArgumentParser(description="Unified Headless H2H & Solo Evaluation Scorecard")
    parser.add_argument("--map", default="ifac_roboracer", help="Track map name")
    parser.add_argument("--traj", default="minimum_curvature", help="Trajectory type")
    parser.add_argument(
        "--cells",
        default=",".join(ALL_CELLS),
        help=f"Comma-separated subset of cells: {','.join(ALL_CELLS)}",
    )
    parser.add_argument("--solo-laps", type=int, default=3)
    parser.add_argument("--solo-timeout", type=float, default=35.0)
    parser.add_argument("--h2h-laps", type=int, default=3)
    parser.add_argument("--h2h-timeout", type=float, default=45.0)
    parser.add_argument("--fuzz-cases", type=int, default=12)
    parser.add_argument("--fuzz-gap", type=float, default=2.2)
    parser.add_argument("--fuzz-timeout", type=float, default=8.0)
    parser.add_argument("--out", default=str(REPO_ROOT / "out" / "eval_h2h_scorecard.json"))
    args = parser.parse_args()

    cells = [c.strip() for c in args.cells.split(",") if c.strip()]
    for c in cells:
        if c not in ALL_CELLS:
            print(f"[ERROR] Unknown cell '{c}'. Valid: {', '.join(ALL_CELLS)}", file=sys.stderr)
            return 2

    log_dir = REPO_ROOT / "out" / "eval_h2h_logs"
    log_dir.mkdir(parents=True, exist_ok=True)

    results: List[CellResult] = []
    for cell in cells:
        results.append(
            run_cell(
                cell=cell,
                map_name=args.map,
                traj=args.traj,
                solo_laps=args.solo_laps,
                solo_timeout=args.solo_timeout,
                h2h_laps=args.h2h_laps,
                h2h_timeout=args.h2h_timeout,
                fuzz_cases=args.fuzz_cases,
                fuzz_gap=args.fuzz_gap,
                fuzz_timeout=args.fuzz_timeout,
                log_dir=log_dir,
            )
        )

    stage1 = [r.score_pct for r in results if r.oracle]
    stage2 = [r.score_pct for r in results if not r.oracle]
    overall = round(sum(r.score_pct for r in results) / len(results), 1) if results else 0.0
    stage1_avg = round(sum(stage1) / len(stage1), 1) if stage1 else None
    stage2_avg = round(sum(stage2) / len(stage2), 1) if stage2 else None

    report = {
        "map": args.map,
        "traj": args.traj,
        "overall_score_pct": overall,
        "stage1_oracle_score_pct": stage1_avg,
        "stage2_sensor_score_pct": stage2_avg,
        "all_passed": all(r.passed for r in results),
        "cells": [asdict(r) for r in results],
    }
    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(report, indent=2), encoding="utf-8")

    print("\n" + "=" * 72)
    print(f"  H2H & SOLO SCORECARD  (map={args.map}, traj={args.traj})")
    print("=" * 72)
    print(f"  {'CELL':<14} {'OPP':<6} {'ORACLE':<7} {'SCORE':>7}  {'STATUS':<6}  {'TIME':>6}")
    print("-" * 72)
    for r in results:
        st = "PASS" if r.passed else ("ERR" if r.error else "FAIL")
        print(
            f"  {r.cell:<14} {str(r.opp):<6} {str(r.oracle):<7} "
            f"{r.score_pct:6.1f}%  {st:<6}  {r.elapsed_s:5.1f}s"
        )
    print("-" * 72)
    if stage1_avg is not None:
        print(f"  Stage 1 (ORACLE=true)  Average : {stage1_avg:5.1f}%")
    if stage2_avg is not None:
        print(f"  Stage 2 (ORACLE=false) Average : {stage2_avg:5.1f}%")
    print(f"  OVERALL COMPOSITE SCORE        : {overall:5.1f}%")
    print(f"  JSON Report                    : {out_path}")
    print("=" * 72)
    return 0 if report["all_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
