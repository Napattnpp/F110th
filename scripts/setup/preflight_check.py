#!/usr/bin/env python3
"""ORIN1 & Sim2Real Pre-Flight Readiness Checker for IFAC 2026 F1TENTH.

Checks:
  1. Hardware & Network (VESC, LiDAR, ICM-20948, Gamepad, UDP rmem_max; SKIP in sim container).
  2. ROS 2 & ORIN1 Config Integrity (setup.bash, DDS env, LU_table CSV, IMU axis, servo symmetry).
  3. Python / Numba JIT Readiness (imports, FrenetLatticePlanner.warmup() + 50-tick <10 ms/tick).
  4. Live Mode (--mode live): topic Hz (/scan, /odom, /imu, /drive) & Soteria /scan->/drive latency.
  5. Optional --imu-sign-test: 5s interactive push-forward check of imu_long_accel_axis sign.

Exit code: 0 iff zero FAIL/RED checks.
"""

import argparse
import glob
import math
import os
import platform
import subprocess
import sys
import time
from pathlib import Path
from typing import List, Tuple

import numpy as np

try:
    import yaml
except ImportError:
    yaml = None

GREEN = "\033[92m"
YELLOW = "\033[93m"
RED = "\033[91m"
CYAN = "\033[96m"
RESET = "\033[0m"


def find_repo_root() -> Path:
    curr = Path(__file__).resolve().parent
    for p in [curr] + list(curr.parents):
        if (p / "src" / "race_bringup").is_dir():
            return p
    return Path.cwd()


def is_physical_orin_host() -> bool:
    """True on physical Jetson (or non-Docker Linux hardware); False in macOS or x86/sim Docker."""
    if os.path.exists("/etc/nv_tegra_release"):
        return True
    if platform.system() != "Linux":
        return False
    if os.path.exists("/.dockerenv"):
        return False
    return True


class CheckRecorder:
    def __init__(self) -> None:
        self.rows: List[Tuple[str, str, str]] = []  # (status, name, detail)

    def add(self, status: str, name: str, detail: str) -> None:
        self.rows.append((status, name, detail))
        color = {
            "PASS": GREEN,
            "WARN": YELLOW,
            "FAIL": RED,
            "SKIP": CYAN,
            "INFO": CYAN,
        }.get(status, "")
        print(f"  [{color}{status:4s}{RESET}] {name}: {detail}")

    def has_fail(self) -> bool:
        return any(s == "FAIL" for s, _, _ in self.rows)

    def summary(self) -> Tuple[int, int, int, int]:
        p = sum(1 for s, _, _ in self.rows if s == "PASS")
        w = sum(1 for s, _, _ in self.rows if s == "WARN")
        f = sum(1 for s, _, _ in self.rows if s == "FAIL")
        sk = sum(1 for s, _, _ in self.rows if s in ("SKIP", "INFO"))
        return p, w, f, sk


def check_hardware_and_network(rec: CheckRecorder) -> None:
    print(f"\n{CYAN}=== 1. Hardware & Network ==={RESET}")
    if not is_physical_orin_host():
        rec.add("SKIP", "Physical USB/I2C/LiDAR", "Sim container / non-Jetson host detected")
        rec.add("SKIP", "Kernel UDP rmem_max", "Sim container / non-Jetson host detected")
        return

    # VESC
    if os.path.exists("/dev/sensors/vesc"):
        rec.add("PASS", "VESC serial", "/dev/sensors/vesc present")
    else:
        rec.add("FAIL", "VESC serial", "/dev/sensors/vesc missing")

    # LiDAR (RPLiDAR USB or Hokuyo Ethernet 192.168.0.10)
    if os.path.exists("/dev/sensors/rplidar"):
        rec.add("PASS", "LiDAR device", "/dev/sensors/rplidar present")
    else:
        ping = subprocess.run(
            ["ping", "-c", "1", "-W", "1", "192.168.0.10"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        if ping.returncode == 0:
            rec.add("PASS", "LiDAR device", "Hokuyo 192.168.0.10 reachable")
        else:
            rec.add("FAIL", "LiDAR device", "Neither /dev/sensors/rplidar nor Hokuyo 192.168.0.10 found")

    # ICM-20948 I2C
    if os.path.exists("/dev/i2c-7"):
        rec.add("PASS", "ICM-20948 I2C", "/dev/i2c-7 present")
    else:
        rec.add("FAIL", "ICM-20948 I2C", "/dev/i2c-7 missing")

    # Gamepad
    js_devs = sorted(glob.glob("/dev/input/js*"))
    if js_devs:
        rec.add("PASS", "Gamepad", f"Found {js_devs[0]}")
    else:
        rec.add("WARN", "Gamepad", "No /dev/input/js* found (required for deadman switch on real car)")

    # UDP rmem_max
    try:
        with open("/proc/sys/net/core/rmem_max", "r") as f:
            rmem = int(f.read().strip())
        if rmem >= 2147483647:
            rec.add("PASS", "net.core.rmem_max", f"{rmem} (>= 2147483647)")
        else:
            rec.add("WARN", "net.core.rmem_max", f"{rmem} (< 2147483647; CycloneDDS recommends 2GB)")
    except Exception as exc:
        rec.add("WARN", "net.core.rmem_max", f"Unreadable: {exc}")


def check_ros_and_orin1_config(rec: CheckRecorder, repo: Path) -> Tuple[str, str]:
    print(f"\n{CYAN}=== 2. ROS 2 & ORIN1 Config Integrity ==={RESET}")
    setup_bash = repo / "out" / "install" / "setup.bash"
    if setup_bash.is_file():
        rec.add("PASS", "Workspace build", str(setup_bash))
    else:
        rec.add("FAIL", "Workspace build", f"Missing {setup_bash}")

    dom = os.environ.get("ROS_DOMAIN_ID", "<unset (default 0)>")
    dds = os.environ.get("CYCLONEDDS_URI", "<unset>")
    rec.add("INFO", "ROS 2 DDS env", f"ROS_DOMAIN_ID={dom}, CYCLONEDDS_URI={dds}")

    imu_topic = "/imu/data_raw"
    imu_axis = "x"

    l1_path = repo / "src" / "race_bringup" / "config" / "ORIN1" / "l1_params.yaml"
    if l1_path.is_file() and yaml is not None:
        with open(l1_path, "r") as f:
            l1 = yaml.safe_load(f).get("controller", {}).get("ros__parameters", {})
        lut_name = l1.get("LU_table") or l1.get("LUT_name")
        if "LU_table" not in l1:
            rec.add("FAIL", "ORIN1 l1_params.yaml", "Missing LU_table key (controller_manager expects LU_table)")
        else:
            lut_csv = repo / "src" / "control" / "steering_lookup" / "cfg" / f"{lut_name}_lookup_table.csv"
            if lut_csv.exists():
                rec.add("PASS", "ORIN1 Pacejka LUT", f"LU_table={lut_name} -> {lut_csv.name} exists")
            else:
                rec.add("FAIL", "ORIN1 Pacejka LUT", f"Missing CSV: {lut_csv}")

        imu_topic = str(l1.get("imu_topic", "/vesc/sensors/imu/raw"))
        imu_axis = str(l1.get("imu_long_accel_axis", "-y"))
        rec.add("PASS", "ORIN1 IMU config", f"imu_topic={imu_topic}, imu_long_accel_axis={imu_axis}")

        if "lattice_mu_eff" in l1 and "lattice_t_delay" in l1:
            mu_eff = float(l1["lattice_mu_eff"])
            t_delay = float(l1["lattice_t_delay"])
            if 0.35 <= mu_eff <= 1.10 and 0.0 <= t_delay <= 0.15:
                rec.add("PASS", "ORIN1 LATTICE dynamics", f"lattice_mu_eff={mu_eff:.3f}, lattice_t_delay={t_delay:.4f} s")
            else:
                rec.add("FAIL", "ORIN1 LATTICE dynamics", f"Out of range: lattice_mu_eff={mu_eff}, lattice_t_delay={t_delay}")
        else:
            rec.add("WARN", "ORIN1 LATTICE dynamics", "Missing lattice_mu_eff / lattice_t_delay in ORIN1/l1_params.yaml (defaults 0.72 / 0.045 s)")

        if "traction_max_accel" in l1:
            t_acc = float(l1["traction_max_accel"])
            if 0.8 <= t_acc <= 4.0:
                rec.add("PASS", "ORIN1 traction limiter", f"traction_max_accel={t_acc:.2f} m/s^2 (asymmetric; braking un-choked)")
            else:
                rec.add("WARN", "ORIN1 traction limiter", f"traction_max_accel={t_acc:.2f} m/s^2 (expected 0.8..4.0)")
        else:
            rec.add("WARN", "ORIN1 traction limiter", "Missing traction_max_accel in ORIN1/l1_params.yaml (disabled)")
    else:
        rec.add("FAIL", "ORIN1 l1_params.yaml", f"Missing or PyYAML unavailable ({l1_path})")

    vesc_path = repo / "src" / "race_bringup" / "config" / "ORIN1" / "vesc.yaml"
    if vesc_path.is_file() and yaml is not None:
        with open(vesc_path, "r") as f:
            vcfg = yaml.safe_load(f)
        gp = vcfg.get("/**", {}).get("ros__parameters", {})
        wb = float(vcfg.get("vesc_to_odom_node", {}).get("ros__parameters", {}).get("wheelbase", 0.0))
        if 0.25 <= wb <= 0.36:
            rec.add("PASS", "ORIN1 wheelbase", f"{wb:.3f} m")
        else:
            rec.add("FAIL", "ORIN1 wheelbase", f"Suspicious wheelbase={wb:.3f} m")

        s_min = float(gp.get("servo_min", 0.0))
        s_max = float(gp.get("servo_max", 1.0))
        s_off = float(gp.get("steering_angle_to_servo_offset", 0.5))
        s_gain = abs(float(gp.get("steering_angle_to_servo_gain", 1.0)))
        right_rad = (s_off - s_min) / max(s_gain, 1e-4)
        left_rad = (s_max - s_off) / max(s_gain, 1e-4)
        asym = abs(left_rad - right_rad)
        if asym > 0.04:
            rec.add(
                "WARN",
                "ORIN1 servo symmetry",
                f"Asymmetric steering lock: -{right_rad:.3f} rad vs +{left_rad:.3f} rad (diff={asym:.3f} rad; re-center servo horn on Day 1!)",
            )
        else:
            rec.add("PASS", "ORIN1 servo symmetry", f"-{right_rad:.3f} / +{left_rad:.3f} rad")

        ti_acc = float(vcfg.get("throttle_interpolator", {}).get("ros__parameters", {}).get("max_acceleration", 0.0))
        if ti_acc >= 3.5:
            rec.add("PASS", "ORIN1 smoother braking ceiling", f"throttle_interpolator max_acceleration={ti_acc:.2f} m/s^2 (>=3.5)")
        else:
            rec.add(
                "WARN",
                "ORIN1 smoother braking ceiling",
                f"throttle_interpolator max_acceleration={ti_acc:.2f} m/s^2 (<3.5; symmetric smoother chokes emergency braking!)",
            )

        c_max = float(gp.get("current_max", 0.0))
        if c_max > 45.0:
            rec.add(
                "WARN",
                "ORIN1 VESC current_max",
                f"current_max={c_max:.1f} A (>45 A; cap Motor Current Max to 25-35 A in VESC Tool on Day 1 for slippery floors!)",
            )
        else:
            rec.add("PASS", "ORIN1 VESC current_max", f"current_max={c_max:.1f} A (<=45 A)")
    else:
        rec.add("FAIL", "ORIN1 vesc.yaml", f"Missing or PyYAML unavailable ({vesc_path})")

    amcl_path = repo / "src" / "race_bringup" / "config" / "amcl.yaml"
    if amcl_path.is_file() and yaml is not None:
        with open(amcl_path, "r") as f:
            ap = yaml.safe_load(f).get("amcl", {}).get("ros__parameters", {})
        ra_s = float(ap.get("recovery_alpha_slow", 0.0))
        ra_f = float(ap.get("recovery_alpha_fast", 0.0))
        tf_tol = float(ap.get("transform_tolerance", 1.0))
        if ra_s == 0.0 and ra_f == 0.0 and tf_tol <= 0.3:
            rec.add("PASS", "AMCL anti-kidnap & TF guard", f"recovery_alpha=0.0/0.0, transform_tolerance={tf_tol:.2f} s")
        else:
            rec.add("WARN", "AMCL anti-kidnap & TF guard", f"recovery_alpha={ra_s}/{ra_f}, transform_tolerance={tf_tol:.2f} s (risk of mid-race jump/stale TF)")
    else:
        rec.add("WARN", "AMCL config", f"Missing {amcl_path}")

    imu_cfg_path = repo / "src" / "race_bringup" / "config" / "ORIN1" / "icm20948.yaml"
    if imu_cfg_path.is_file() and yaml is not None:
        with open(imu_cfg_path, "r") as f:
            ip = yaml.safe_load(f).get("/**", {}).get("ros__parameters", {})
        ar_g = float(ip.get("accel_range_g", 2))
        if ar_g >= 4.0:
            rec.add("PASS", "ICM-20948 accel_range_g", f"±{ar_g:.0f}g (avoids false ±2g clipping)")
        else:
            rec.add("WARN", "ICM-20948 accel_range_g", f"±{ar_g:.0f}g (bump to >=4g to prevent impact clipping)")
    else:
        rec.add("WARN", "ICM-20948 config", f"Missing {imu_cfg_path}")

    return imu_topic, imu_axis


def check_numba_and_lattice(rec: CheckRecorder, repo: Path) -> None:
    print(f"\n{CYAN}=== 3. Python / Numba JIT Readiness ==={RESET}")
    ctrl_root = str(repo / "src" / "control" / "controller")
    if ctrl_root not in sys.path:
        sys.path.insert(0, ctrl_root)
    try:
        import numba
        import scipy
        from controller.frenet_lattice import FrenetLatticePlanner
        from controller.cbf_shield import LiDARCBFShield

        rec.add("PASS", "Core imports", f"numba={numba.__version__}, scipy={scipy.__version__}, lattice+shield OK")
    except Exception as exc:
        rec.add("FAIL", "Core imports", f"{exc}")
        return

    diag_missing = []
    for mod in ("rosbag2_py", "PIL", "matplotlib", "sklearn", "yaml"):
        try:
            __import__(mod)
        except Exception as exc:
            diag_missing.append(f"{mod} ({exc})")
    if diag_missing:
        rec.add("FAIL", "Diagnostic/SysID imports", "Missing: " + ", ".join(diag_missing))
    else:
        rec.add("PASS", "Diagnostic/SysID imports", "rosbag2_py, PIL, matplotlib, sklearn, yaml OK")

    try:
        planner = FrenetLatticePlanner(wheelbase=0.30, max_steer_rate=2.8, mu_eff=0.72, t_delay=0.045)
        shield = LiDARCBFShield(wheelbase=0.30, t_delay=0.045)
        t0 = time.perf_counter()
        planner.warmup()
        jit_ms = (time.perf_counter() - t0) * 1e3

        th = np.linspace(0.0, 2.0 * np.pi, 400, endpoint=False)
        wp = np.zeros((400, 8), dtype=np.float64)
        wp[:, 0] = 6.0 * np.cos(th)
        wp[:, 1] = 4.0 * np.sin(th)
        wp[:, 2] = np.arctan2(4.0 * np.cos(th), -6.0 * np.sin(th))
        wp[:, 3] = 5.0
        wp[:, 4] = 0.80
        wp[:, 5] = 0.80
        wp[:, 6] = 0.20
        wp[:, 7] = np.linspace(0.0, 31.8, 400, endpoint=False)
        pose = np.array([[6.0, 0.0, np.pi / 2.0]], dtype=np.float64)
        obs = np.array([[2.0, 0.0, 0.0, 0.20, 1.0]], dtype=np.float64)

        class _DummyScan:
            angle_min = -2.3561945
            angle_max = 2.3561945
            ranges = np.full(1080, 3.0, dtype=np.float64)

        scan = _DummyScan()
        dts = []
        for _ in range(50):
            ts = time.perf_counter()
            planner.plan(pose, 3.0, wp, 31.8, obs)
            shield.filter(3.0, 0.05, 3.0, scan)
            dts.append((time.perf_counter() - ts) * 1e3)
        mean_ms = float(np.mean(dts))
        p95_ms = float(np.percentile(dts, 95))
        if mean_ms < 10.0:
            rec.add("PASS", "Numba LATTICE+CBF timing", f"JIT={jit_ms:.0f} ms | 50 ticks mean={mean_ms:.3f} ms, p95={p95_ms:.3f} ms (<10 ms)")
        else:
            rec.add("FAIL", "Numba LATTICE+CBF timing", f"mean={mean_ms:.2f} ms >= 10.0 ms")
    except Exception as exc:
        rec.add("FAIL", "Numba LATTICE+CBF timing", f"{exc}")


def check_live_ros_topics(rec: CheckRecorder, duration: float, imu_topic: str) -> None:
    print(f"\n{CYAN}=== 4. Live ROS 2 Topic Rates & Soteria Latency ({duration:.1f}s) ==={RESET}")
    try:
        import rclpy
        from rclpy.node import Node
        from ackermann_msgs.msg import AckermannDriveStamped
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import Imu, LaserScan
    except Exception as exc:
        rec.add("FAIL", "ROS 2 rclpy import", f"Source /opt/ros/humble/setup.bash ({exc})")
        return

    if not rclpy.ok():
        rclpy.init()

    class _ProbeNode(Node):
        def __init__(self) -> None:
            super().__init__("preflight_probe")
            self.counts = {"scan": 0, "odom": 0, "imu": 0, "drive": 0}
            self.last_scan_stamp = None
            self.latencies_ms: List[float] = []
            self.create_subscription(LaserScan, "/scan", self._scan_cb, 10)
            self.create_subscription(Odometry, "/car_state/odom", self._odom_cb, 10)
            self.create_subscription(Odometry, "/odom", self._odom_cb, 10)
            self.create_subscription(Imu, imu_topic, self._imu_cb, 10)
            if imu_topic != "/vesc/sensors/imu/raw":
                self.create_subscription(Imu, "/vesc/sensors/imu/raw", self._imu_cb, 10)
            self.create_subscription(AckermannDriveStamped, "/drive", self._drive_cb, 10)

        @staticmethod
        def _st(msg) -> float:
            s = msg.header.stamp
            return float(s.sec) + float(s.nanosec) * 1e-9

        def _scan_cb(self, msg: LaserScan) -> None:
            self.counts["scan"] += 1
            st = self._st(msg)
            if st > 0.0:
                self.last_scan_stamp = st

        def _odom_cb(self, _msg: Odometry) -> None:
            self.counts["odom"] += 1

        def _imu_cb(self, _msg: Imu) -> None:
            self.counts["imu"] += 1

        def _drive_cb(self, msg: AckermannDriveStamped) -> None:
            self.counts["drive"] += 1
            st = self._st(msg)
            if self.last_scan_stamp is not None and st > 0.0:
                dt_ms = (st - self.last_scan_stamp) * 1e3
                if 0.0 <= dt_ms <= 250.0:
                    self.latencies_ms.append(dt_ms)

    node = _ProbeNode()
    t_end = time.monotonic() + duration
    while time.monotonic() < t_end and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)

    scan_hz = node.counts["scan"] / duration
    odom_hz = node.counts["odom"] / duration
    imu_hz = node.counts["imu"] / duration
    drive_hz = node.counts["drive"] / duration

    rec.add("PASS" if scan_hz >= 10.0 else "FAIL", "/scan rate", f"{scan_hz:.1f} Hz (min 10 Hz)")
    rec.add("PASS" if odom_hz >= 20.0 else "FAIL", "/odom rate", f"{odom_hz:.1f} Hz (min 20 Hz)")
    if imu_hz >= 10.0:
        rec.add("PASS", f"IMU ({imu_topic})", f"{imu_hz:.1f} Hz")
    else:
        rec.add("WARN" if is_physical_orin_host() else "INFO", f"IMU ({imu_topic})", f"{imu_hz:.1f} Hz (expected absent in pure Gym sim)")
    rec.add("PASS" if drive_hz >= 35.0 else "FAIL", "/drive rate", f"{drive_hz:.1f} Hz (min 35 Hz)")

    if node.latencies_ms:
        p95 = float(np.percentile(node.latencies_ms, 95))
        mean = float(np.mean(node.latencies_ms))
        if p95 <= 45.0:
            rec.add("PASS", "Soteria /scan->/drive latency", f"mean={mean:.1f} ms, p95={p95:.1f} ms (<= 45 ms cliff)")
        else:
            rec.add("FAIL", "Soteria /scan->/drive latency", f"p95={p95:.1f} ms > 45 ms Soteria cliff!")
    else:
        rec.add("WARN", "Soteria /scan->/drive latency", "No matched /scan + /drive timestamps observed")

    node.destroy_node()


def run_imu_sign_test(rec: CheckRecorder, imu_topic: str, imu_axis: str) -> None:
    print(f"\n{CYAN}=== 5. Interactive IMU Longitudinal Axis Sign Test ({imu_topic}, axis='{imu_axis}') ==={RESET}")
    try:
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import Imu
    except Exception as exc:
        rec.add("FAIL", "IMU sign test", f"rclpy unavailable: {exc}")
        return

    if not rclpy.ok():
        rclpy.init()

    print("  >>> Push the car smoothly FORWARD over the next 5.0 seconds...")
    samples: List[float] = []

    class _ImuNode(Node):
        def __init__(self) -> None:
            super().__init__("preflight_imu_sign")
            self.create_subscription(Imu, imu_topic, self._cb, 10)

        def _cb(self, msg: Imu) -> None:
            ax = imu_axis.strip().lower()
            if ax == "x":
                val = float(msg.linear_acceleration.x)
            elif ax == "-x":
                val = -float(msg.linear_acceleration.x)
            elif ax == "y":
                val = float(msg.linear_acceleration.y)
            else:
                val = -float(msg.linear_acceleration.y)
            samples.append(val)

    node = _ImuNode()
    t_end = time.monotonic() + 5.0
    while time.monotonic() < t_end and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()

    if len(samples) < 10:
        rec.add("FAIL", "IMU sign test", f"Received only {len(samples)} messages on {imu_topic}")
        return
    arr = np.asarray(samples) - float(np.median(samples[: min(10, len(samples))]))
    peak_pos = float(np.max(arr))
    peak_neg = float(np.min(arr))
    if peak_pos > abs(peak_neg) and peak_pos > 0.3:
        rec.add("PASS", "IMU sign test", f"Forward push registered +{peak_pos:.2f} m/s^2 on axis '{imu_axis}' (correct!)")
    else:
        rec.add("FAIL", "IMU sign test", f"Peak pos=+{peak_pos:.2f}, neg={peak_neg:.2f} m/s^2 — flip imu_long_accel_axis in ORIN1/l1_params.yaml!")


def check_launch_dry_parse(rec: CheckRecorder, repo: Path) -> None:
    print(f"\n{CYAN}=== 3b. Launch File Dry-Parse ==={RESET}")
    try:
        import importlib.util
        from launch.actions import DeclareLaunchArgument
        from ament_index_python.packages import get_package_share_directory
        get_package_share_directory("race_bringup")
    except Exception as exc:
        rec.add("SKIP", "Launch dry-parse", f"ROS 2 launch environment unavailable ({exc})")
        return

    launch_dir = repo / "src" / "race_bringup" / "launch"
    expected_args = {"ctrl_algo", "racecar_version", "LU_table"}
    for fname in ("timetrials_launch.py", "qualifying_launch.py", "head_to_head_launch.py"):
        fpath = launch_dir / fname
        if not fpath.is_file():
            rec.add("FAIL", f"Launch {fname}", f"Missing {fpath}")
            continue
        try:
            spec = importlib.util.spec_from_file_location(fpath.stem, str(fpath))
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)
            ld = mod.generate_launch_description()
            declared = {e.name for e in ld.entities if isinstance(e, DeclareLaunchArgument)}
            missing = sorted(expected_args - declared)
            if missing:
                rec.add("FAIL", f"Launch {fname}", f"Missing launch args: {missing}")
            else:
                rec.add("PASS", f"Launch {fname}", f"generate_launch_description() OK ({len(declared)} args)")
        except Exception as exc:
            rec.add("FAIL", f"Launch {fname}", f"{exc}")


def main() -> int:
    ap = argparse.ArgumentParser(description="ORIN1 & Sim2Real Pre-Flight Readiness Checker")
    ap.add_argument("--mode", choices=["live", "offline"], default="live", help="Check mode (live spins ROS 2 topics)")
    ap.add_argument("--duration", type=float, default=5.0, help="Live topic sampling window [s]")
    ap.add_argument("--imu-sign-test", action="store_true", help="Interactive 5s push-forward IMU axis sign check")
    args = ap.parse_args()

    repo = find_repo_root()
    rec = CheckRecorder()

    check_hardware_and_network(rec)
    imu_topic, imu_axis = check_ros_and_orin1_config(rec, repo)
    check_numba_and_lattice(rec, repo)
    check_launch_dry_parse(rec, repo)

    if args.mode == "live":
        check_live_ros_topics(rec, args.duration, imu_topic)
    if args.imu_sign_test:
        run_imu_sign_test(rec, imu_topic, imu_axis)

    p, w, f, sk = rec.summary()
    verdict = f"{RED}NO-GO (FAIL){RESET}" if f > 0 else (f"{YELLOW}GO WITH WARNINGS{RESET}" if w > 0 else f"{GREEN}ALL GREEN — GO TO GRID{RESET}")
    print(f"\n============================================================")
    print(f"  PRE-FLIGHT VERDICT : {verdict}")
    print(f"  Counts             : PASS={p}  WARN={w}  FAIL={f}  SKIP/INFO={sk}")
    print(f"============================================================")
    return 1 if rec.has_fail() else 0


if __name__ == "__main__":
    raise SystemExit(main())
