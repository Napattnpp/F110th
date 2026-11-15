#!/usr/bin/env python3
"""
F1TENTH — System Latency & Loop-Rate Diagnostic Profiler
========================================================
Measures real-time end-to-end transport delays and node publication rates
across the active autonomous racing stack:
- Sensor capture timestamp to controller command dispatch (/scan -> /drive)
- Multiplexer switching delay (/drive -> /ackermann_cmd)
- Sensor and control publication loop rates (Hz) & jitter (std dev in ms)
- Clock skew & message transport delay (header.stamp vs receipt time)

Usage:
    python3 scripts/benchmarks/profile_latency.py [--duration SECONDS] [--json-out PATH]
    make latency_check [DURATION=15]
"""

import argparse
import json
import os
import signal
import sys
import time
from collections import deque
from typing import Deque, Dict, List, Optional, Tuple

import numpy as np


class TopicStats:
    """Tracks frequency, jitter, and timestamp delta for a single topic."""

    def __init__(self, name: str, window_size: int = 100):
        self.name = name
        self.window_size = window_size
        self.recv_times: Deque[float] = deque(maxlen=window_size)
        self.intervals_ms: Deque[float] = deque(maxlen=window_size)
        self.header_stamps: Deque[float] = deque(maxlen=window_size)
        self.transport_delays_ms: Deque[float] = deque(maxlen=window_size)
        self.last_recv_time: Optional[float] = None
        self.last_header_stamp: Optional[float] = None
        self.total_count: int = 0

    def record(self, recv_time: float, header_stamp: Optional[float] = None):
        self.total_count += 1
        if self.last_recv_time is not None:
            dt_ms = (recv_time - self.last_recv_time) * 1000.0
            self.intervals_ms.append(dt_ms)
        self.last_recv_time = recv_time
        self.recv_times.append(recv_time)

        if header_stamp is not None and header_stamp > 0:
            self.last_header_stamp = header_stamp
            self.header_stamps.append(header_stamp)
            transport_ms = (recv_time - header_stamp) * 1000.0
            # Guard against sim vs wall time large offsets
            if abs(transport_ms) < 10000.0:
                self.transport_delays_ms.append(transport_ms)

    @property
    def current_hz(self) -> float:
        if len(self.recv_times) < 2:
            return 0.0
        duration = self.recv_times[-1] - self.recv_times[0]
        if duration <= 0:
            return 0.0
        return (len(self.recv_times) - 1) / duration

    @property
    def jitter_ms(self) -> float:
        if len(self.intervals_ms) < 2:
            return 0.0
        return float(np.std(self.intervals_ms))

    @property
    def mean_transport_ms(self) -> float:
        if not self.transport_delays_ms:
            return 0.0
        return float(np.mean(self.transport_delays_ms))

    @property
    def p95_transport_ms(self) -> float:
        if not self.transport_delays_ms:
            return 0.0
        return float(np.percentile(self.transport_delays_ms, 95))


class SystemLatencyProfiler:
    """ROS 2 Node that profiles end-to-end latency across sensors, controllers, and mux."""

    def __init__(self, args):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

        self.rclpy = rclpy
        self.node = Node("system_latency_profiler")
        self.args = args

        # Sensor & Control Topics
        self.topics = {
            "scan": TopicStats(args.scan_topic),
            "loc": TopicStats(args.loc_topic),
            "odom": TopicStats(args.odom_topic),
            "drive": TopicStats(args.drive_topic),
            "mux": TopicStats(args.mux_topic),
            "imu": TopicStats(args.imu_topic),
        }

        # Pipeline Delays (Sensor -> Localization -> Controller -> Mux)
        self.sensor_to_loc_ms: Deque[float] = deque(maxlen=200)
        self.sensor_to_drive_ms: Deque[float] = deque(maxlen=200)
        self.drive_to_mux_ms: Deque[float] = deque(maxlen=200)

        # Best-effort & Reliable QoS
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            durability=DurabilityPolicy.VOLATILE,
        )
        cmd_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self._init_subscribers(sensor_qos, cmd_qos)

        self.start_wall_time = time.time()
        self.last_print_time = time.time()

        # Timer for live terminal dashboard
        self.timer = self.node.create_timer(1.0, self.render_dashboard)

    def _init_subscribers(self, sensor_qos, cmd_qos):
        try:
            from sensor_msgs.msg import LaserScan, Imu
            from nav_msgs.msg import Odometry
            from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
            from ackermann_msgs.msg import AckermannDriveStamped
        except ImportError as e:
            self.node.get_logger().error(f"ROS 2 message definitions missing: {e}")
            sys.exit(1)

        # 1. LiDAR /scan
        self.node.create_subscription(
            LaserScan, self.args.scan_topic, self._on_scan, sensor_qos
        )

        # 2. Localization Pose (/car_state/pose, /pf/viz/inferred_pose, or /amcl_pose)
        # Try subscribing with PoseStamped first; fallback to Odometry/PoseWithCovariance
        self._sub_loc(sensor_qos)

        # 3. Odometry /odom
        self.node.create_subscription(
            Odometry, self.args.odom_topic, self._on_odom, sensor_qos
        )

        # 4. IMU /imu/data
        self.node.create_subscription(
            Imu, self.args.imu_topic, self._on_imu, sensor_qos
        )

        # 5. Controller Output /drive
        self.node.create_subscription(
            AckermannDriveStamped, self.args.drive_topic, self._on_drive, cmd_qos
        )

        # 6. Mux Output /ackermann_cmd
        self.node.create_subscription(
            AckermannDriveStamped, self.args.mux_topic, self._on_mux, cmd_qos
        )

    def _sub_loc(self, qos):
        from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
        from nav_msgs.msg import Odometry

        topic = self.args.loc_topic
        if "amcl" in topic.lower():
            self.node.create_subscription(PoseWithCovarianceStamped, topic, self._on_loc, qos)
        elif "odom" in topic.lower():
            self.node.create_subscription(Odometry, topic, self._on_loc, qos)
        else:
            self.node.create_subscription(PoseStamped, topic, self._on_loc, qos)

    def _to_sec(self, stamp) -> float:
        return stamp.sec + stamp.nanosec * 1e-9

    def _on_scan(self, msg):
        recv_t = time.time()
        stamp_t = self._to_sec(msg.header.stamp)
        self.topics["scan"].record(recv_t, stamp_t)

    def _on_loc(self, msg):
        recv_t = time.time()
        stamp_t = self._to_sec(msg.header.stamp)
        self.topics["loc"].record(recv_t, stamp_t)

        # Calculate Sensor -> Localization Latency (scan header to pose estimation)
        scan_stamp = self.topics["scan"].last_header_stamp
        if scan_stamp is not None and scan_stamp > 0:
            delta_ms = (stamp_t - scan_stamp) * 1000.0
            if 0.0 <= delta_ms < 500.0:
                self.sensor_to_loc_ms.append(delta_ms)

    def _on_odom(self, msg):
        recv_t = time.time()
        stamp_t = self._to_sec(msg.header.stamp)
        self.topics["odom"].record(recv_t, stamp_t)

    def _on_imu(self, msg):
        recv_t = time.time()
        stamp_t = self._to_sec(msg.header.stamp)
        self.topics["imu"].record(recv_t, stamp_t)

    def _on_drive(self, msg):
        recv_t = time.time()
        stamp_t = self._to_sec(msg.header.stamp)
        self.topics["drive"].record(recv_t, stamp_t)

        # Calculate Sensor -> Drive Age (Latency between newest scan and control command)
        scan_stamp = self.topics["scan"].last_header_stamp
        if scan_stamp is not None and scan_stamp > 0:
            delta_ms = (stamp_t - scan_stamp) * 1000.0
            if 0.0 <= delta_ms < 500.0:
                self.sensor_to_drive_ms.append(delta_ms)

    def _on_mux(self, msg):
        recv_t = time.time()
        stamp_t = self._to_sec(msg.header.stamp)
        self.topics["mux"].record(recv_t, stamp_t)

        # Calculate Drive -> Mux Delay
        drive_stamp = self.topics["drive"].last_header_stamp
        if drive_stamp is not None and drive_stamp > 0:
            delta_ms = (stamp_t - drive_stamp) * 1000.0
            if 0.0 <= delta_ms < 200.0:
                self.drive_to_mux_ms.append(delta_ms)

    def render_dashboard(self):
        """Prints live real-time ASCII dashboard of rates and latencies."""
        elapsed = time.time() - self.start_wall_time
        if self.args.duration and elapsed >= self.args.duration:
            self.rclpy.shutdown()
            return

        # ANSI clear line / formatted print
        print("\033[2J\033[H", end="")
        print("=" * 76)
        print(f"🏎️  F1TENTH REAL-TIME SYSTEM LATENCY & LOOP-RATE PROFILER ({elapsed:.1f}s)")
        print("=" * 76)
        print(f"{'Topic':<22} | {'Rate (Hz)':<10} | {'Jitter (ms)':<12} | {'Transport (ms)':<14} | {'Msgs':<6}")
        print("-" * 76)

        for key, s in self.topics.items():
            hz_str = f"{s.current_hz:.1f} Hz" if s.current_hz > 0 else "OFFLINE"
            jitter_str = f"±{s.jitter_ms:.2f} ms" if s.jitter_ms > 0 else "N/A"
            trans_str = f"{s.mean_transport_ms:.1f} (p95:{s.p95_transport_ms:.1f})" if s.transport_delays_ms else "N/A"
            print(f"{s.name:<22} | {hz_str:<10} | {jitter_str:<12} | {trans_str:<14} | {s.total_count:<6}")

        print("-" * 76)
        print("📊 END-TO-END PIPELINE LATENCIES (Sensor -> Localization -> Controller -> Mux)")
        print("-" * 76)

        if self.sensor_to_loc_ms:
            s2l = list(self.sensor_to_loc_ms)
            print(f"• Sensor -> Loc Delay  (/scan -> /pose)       : "
                  f"Mean: {np.mean(s2l):.1f} ms | Median: {np.median(s2l):.1f} ms | "
                  f"P95: {np.percentile(s2l, 95):.1f} ms | Max: {np.max(s2l):.1f} ms")
        else:
            print("• Sensor -> Loc Delay  (/scan -> /pose)       : Awaiting localization pose...")

        if self.sensor_to_drive_ms:
            s2d = list(self.sensor_to_drive_ms)
            print(f"• Sensor -> Drive Delay (/scan -> /drive)      : "
                  f"Mean: {np.mean(s2d):.1f} ms | Median: {np.median(s2d):.1f} ms | "
                  f"P95: {np.percentile(s2d, 95):.1f} ms | Max: {np.max(s2d):.1f} ms")
        else:
            print("• Sensor -> Drive Delay (/scan -> /drive)      : Awaiting synchronized timestamps...")

        if self.drive_to_mux_ms:
            d2m = list(self.drive_to_mux_ms)
            print(f"• Mux Delay (/drive -> /ackermann_cmd)          : "
                  f"Mean: {np.mean(d2m):.2f} ms | P95: {np.percentile(d2m, 95):.2f} ms | Max: {np.max(d2m):.2f} ms")
        else:
            print("• Mux Delay (/drive -> /ackermann_cmd)          : Awaiting /ackermann_cmd messages...")

        print("=" * 76)
        print("💡 Diagnostic Insights:")
        if self.sensor_to_drive_ms:
            mean_delay_s = np.mean(self.sensor_to_drive_ms) / 1000.0
            print(f"   ► Recommended MAP/L1 Lookahead Time Constant m_l1 ≈ {mean_delay_s:.3f} s")
        if self.sensor_to_loc_ms:
            loc_ms = np.mean(self.sensor_to_loc_ms)
            if loc_ms > 25.0:
                print(f"   ⚠️ Warning: High localization compute delay ({loc_ms:.1f} ms)! Check GPU range_libc status.")
            else:
                print(f"   ✅ Fast localization latency ({loc_ms:.1f} ms).")
        scan_hz = self.topics["scan"].current_hz
        if 0 < scan_hz < 30.0:
            print(f"   ⚠️ Warning: LiDAR rate ({scan_hz:.1f} Hz) is below standard 40 Hz! Check USB/Ethernet bandwidth.")
        drive_hz = self.topics["drive"].current_hz
        if 0 < drive_hz < 25.0:
            print(f"   ⚠️ Warning: Controller rate ({drive_hz:.1f} Hz) is lagging! CPU starvation or solver timeout.")
        print("   (Press Ctrl+C to stop and save summary)")

    def get_summary_report(self) -> Dict:
        """Returns structured JSON-serializable dictionary of performance metrics."""
        report = {
            "duration_sec": time.time() - self.start_wall_time,
            "topics": {},
            "pipeline": {}
        }
        for key, s in self.topics.items():
            report["topics"][s.name] = {
                "total_msgs": s.total_count,
                "mean_hz": round(s.current_hz, 2),
                "jitter_ms": round(s.jitter_ms, 2),
                "transport_mean_ms": round(s.mean_transport_ms, 2),
                "transport_p95_ms": round(s.p95_transport_ms, 2),
            }
        if self.sensor_to_loc_ms:
            s2l = list(self.sensor_to_loc_ms)
            report["pipeline"]["sensor_to_loc"] = {
                "mean_ms": round(float(np.mean(s2l)), 2),
                "median_ms": round(float(np.median(s2l)), 2),
                "p95_ms": round(float(np.percentile(s2l, 95)), 2),
                "max_ms": round(float(np.max(s2l)), 2),
            }
        if self.sensor_to_drive_ms:
            s2d = list(self.sensor_to_drive_ms)
            report["pipeline"]["sensor_to_drive"] = {
                "mean_ms": round(float(np.mean(s2d)), 2),
                "median_ms": round(float(np.median(s2d)), 2),
                "p95_ms": round(float(np.percentile(s2d, 95)), 2),
                "max_ms": round(float(np.max(s2d)), 2),
                "recommended_m_l1_sec": round(float(np.mean(s2d) / 1000.0), 4),
            }
        if self.drive_to_mux_ms:
            d2m = list(self.drive_to_mux_ms)
            report["pipeline"]["drive_to_mux"] = {
                "mean_ms": round(float(np.mean(d2m)), 2),
                "p95_ms": round(float(np.percentile(d2m, 95)), 2),
            }
        return report


def main():
    parser = argparse.ArgumentParser(description="F1TENTH System Latency & Loop-Rate Diagnostic Profiler")
    parser.add_argument("--duration", type=float, default=None, help="Run duration in seconds (default: infinite)")
    parser.add_argument("--scan-topic", default="/scan", help="LiDAR scan topic (default: /scan)")
    parser.add_argument("--loc-topic", default="/car_state/pose", help="Localization pose topic (default: /car_state/pose)")
    parser.add_argument("--odom-topic", default="/odom", help="Odometry topic (default: /odom)")
    parser.add_argument("--imu-topic", default="/imu/data", help="IMU topic (default: /imu/data)")
    parser.add_argument("--drive-topic", default="/drive", help="Controller output topic (default: /drive)")
    parser.add_argument("--mux-topic", default="/ackermann_cmd", help="Mux output topic (default: /ackermann_cmd)")
    parser.add_argument("--json-out", default=None, help="Path to export JSON summary report")
    args = parser.parse_args()

    import rclpy

    rclpy.init()
    profiler = SystemLatencyProfiler(args)

    def signal_handler(sig, frame):
        profiler.rclpy.shutdown()

    signal.signal(signal.SIGINT, signal_handler)

    try:
        profiler.rclpy.spin(profiler.node)
    except Exception:
        pass
    finally:
        report = profiler.get_summary_report()
        print("\n\n" + "=" * 76)
        print("🏁 PROFILING COMPLETED — FINAL SUMMARY")
        print("=" * 76)
        print(json.dumps(report, indent=2))
        if args.json_out:
            os.makedirs(os.path.dirname(os.path.abspath(args.json_out)), exist_ok=True)
            with open(args.json_out, "w") as f:
                json.dump(report, f, indent=2)
            print(f"\n[Saved JSON Report]: {args.json_out}")
        try:
            profiler.node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
