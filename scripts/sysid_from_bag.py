#!/usr/bin/env python3
"""Automated Day-1 ROS 2 Bag System Identification Fitter for F1TENTH (ORIN1).

Implements:
  1. Soteria End-to-End Delay & Safety-Cliff Audit (SRC-216, HSCC '25):
     ROS 2 chain latency tau_ros (mean/p95/max) + actuator cross-correlation lag tau_act.
  2. ERPM & Steering Servo Calibration (SRC-150, SRC-151):
     OLS speed_to_erpm_gain + low-speed kinematic steering gain/offset & asymmetry check.
  3. Dikici et al. <1-min On-Track Pacejka SysID (SRC-075, arXiv:2411.17508):
     Zero-phase butter(2, 0.05) + symmetry mirroring + 4->8->2 LeakyReLU residual MLP
     (pure NumPy Adam, full-batch) + virtual steady-state sweep + Pacejka NLS fit.
  4. Outputs:
     - ORIN1_sysid_pacejka_lookup_table.csv (LookupSteerAngle format)
     - Recommended sim_preset (SLIPPERY / MEDIUM / GRIPPY), YAML snippet, JSON report
     - Before-vs-after open-loop yaw-rate & lateral-velocity RMSE validation.
"""

import argparse
import glob
import json
import math
import os
import re
import shutil
import sqlite3
import sys
import tempfile
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np
import yaml
from scipy.optimize import least_squares
from scipy.signal import butter, sosfiltfilt


# ---------------------------------------------------------------------------
# 1. ROS 2 Bag Loader (rosbag2_py OR sqlite3 + rclpy.serialization fallback)
# ---------------------------------------------------------------------------
def _stamp_sec(header_stamp, bag_ts_ns: int) -> float:
    if header_stamp is not None and (header_stamp.sec > 0 or header_stamp.nanosec > 0):
        return float(header_stamp.sec) + float(header_stamp.nanosec) * 1e-9
    return float(bag_ts_ns) * 1e-9


def load_ros2_bag(bag_dir: str) -> Dict[str, List[Tuple[float, float, object]]]:
    """Read relevant topics from a ROS 2 sqlite3/mcap bag.

    Returns dict mapping topic -> list of (msg_stamp_sec, bag_rx_sec, msg).
    """
    target_topics = {
        "/drive",
        "/vesc/high_level/ackermann_cmd_mux/input/nav_1",
        "/ego_racecar/odom",
        "/car_state/odom",
        "/odom",
        "/scan",
        "/imu",
        "/imu/data_raw",
        "/vesc/sensors/imu/raw",
        "/sensors/core",
        "/vesc/sensors/core",
    }
    data: Dict[str, List[Tuple[float, float, object]]] = {t: [] for t in target_topics}

    # Try rosbag2_py first (handles both sqlite3 and mcap cleanly)
    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message

        info = {}
        meta_path = os.path.join(bag_dir, "metadata.yaml")
        if os.path.exists(meta_path):
            with open(meta_path, "r", encoding="utf-8") as mf:
                meta = yaml.safe_load(mf) or {}
            info = meta.get("rosbag2_bagfile_information") or {}
        storage_id = info.get("storage_identifier") or (
            "mcap" if glob.glob(os.path.join(bag_dir, "*.mcap*")) else "sqlite3"
        )
        is_compressed = bool(info.get("compression_format")) or bool(
            glob.glob(os.path.join(bag_dir, "*.zstd"))
        )
        reader = (
            rosbag2_py.SequentialCompressionReader()
            if is_compressed
            else rosbag2_py.SequentialReader()
        )
        reader.open(
            rosbag2_py.StorageOptions(uri=bag_dir, storage_id=storage_id),
            rosbag2_py.ConverterOptions(
                input_serialization_format="cdr",
                output_serialization_format="cdr",
            ),
        )
        topic_types = {t.name: t.type for t in reader.get_all_topics_and_types()}
        msg_classes = {}
        for t_name in target_topics:
            if t_name in topic_types:
                try:
                    msg_classes[t_name] = get_message(topic_types[t_name])
                except Exception:
                    pass
        while reader.has_next():
            topic, raw, ts_ns = reader.read_next()
            if topic not in msg_classes:
                continue
            msg = deserialize_message(raw, msg_classes[topic])
            hdr = getattr(msg, "header", None)
            st = _stamp_sec(getattr(hdr, "stamp", None), ts_ns)
            data[topic].append((st, float(ts_ns) * 1e-9, msg))
        return data
    except ImportError:
        pass

    # Fallback: direct sqlite3 + rclpy.serialization
    db_files = sorted(glob.glob(os.path.join(bag_dir, "*.db3")))
    if not db_files:
        raise RuntimeError(
            f"No .db3 files found in {bag_dir} and rosbag2_py is unavailable. "
            "Source /opt/ros/humble/setup.bash or pass --synthetic-test."
        )

    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    for db_path in db_files:
        conn = sqlite3.connect(db_path)
        cur = conn.cursor()
        cur.execute("SELECT id, name, type FROM topics")
        id_map = {}
        for tid, tname, ttype in cur.fetchall():
            if tname in target_topics:
                try:
                    id_map[tid] = (tname, get_message(ttype))
                except Exception:
                    pass
        if id_map:
            placeholders = ",".join("?" for _ in id_map)
            cur.execute(
                f"SELECT topic_id, timestamp, data FROM messages WHERE topic_id IN ({placeholders}) ORDER BY timestamp",
                tuple(id_map.keys()),
            )
            for tid, ts_ns, raw in cur.fetchall():
                tname, mcls = id_map[tid]
                msg = deserialize_message(raw, mcls)
                hdr = getattr(msg, "header", None)
                st = _stamp_sec(getattr(hdr, "stamp", None), ts_ns)
                data[tname].append((st, float(ts_ns) * 1e-9, msg))
        conn.close()
    return data


def _pick_first_nonempty(bag_data: Dict, candidates: List[str]):
    for t in candidates:
        if bag_data.get(t):
            return t, bag_data[t]
    return None, []


# ---------------------------------------------------------------------------
# 2. Soteria End-to-End Delay & Actuator Lag (SRC-216)
# ---------------------------------------------------------------------------
def estimate_soteria_delay(
    t_drive: np.ndarray,
    delta_cmd: np.ndarray,
    v_cmd: np.ndarray,
    t_odom: np.ndarray,
    vx_meas: np.ndarray,
    omega_meas: np.ndarray,
    t_scan: Optional[np.ndarray] = None,
    ts_grid: float = 0.005,
) -> Dict[str, float]:
    """Measure ROS 2 chain latency (tau_ros) + actuator dead-time (tau_act)."""
    # 1. ROS 2 chain latency: t_drive - latest sensor timestamp before t_drive
    sensor_t = t_scan if (t_scan is not None and len(t_scan) > 10) else t_odom
    ros_lags = []
    if len(sensor_t) > 5 and len(t_drive) > 5:
        idx = np.searchsorted(sensor_t, t_drive, side="right") - 1
        valid = idx >= 0
        diffs = t_drive[valid] - sensor_t[idx[valid]]
        diffs = diffs[(diffs >= 0.0) & (diffs < 0.25)]
        if len(diffs) > 0:
            ros_lags = diffs

    tau_ros_mean = float(np.mean(ros_lags)) if len(ros_lags) else 0.015
    tau_ros_p95 = float(np.percentile(ros_lags, 95)) if len(ros_lags) else 0.020
    tau_ros_max = float(np.max(ros_lags)) if len(ros_lags) else 0.025

    # 2. Actuator dead-time via normalized cross-correlation over [0, 150ms]
    t0 = max(float(t_drive[0]), float(t_odom[0]))
    t1 = min(float(t_drive[-1]), float(t_odom[-1]))
    if t1 - t0 < 2.0:
        return {
            "tau_ros_mean_ms": tau_ros_mean * 1e3,
            "tau_ros_p95_ms": tau_ros_p95 * 1e3,
            "tau_ros_max_ms": tau_ros_max * 1e3,
            "tau_act_steer_ms": 20.0,
            "tau_act_speed_ms": 20.0,
            "recommended_t_delay_s": round(tau_ros_p95 + 0.020, 4),
            "soteria_cliff_warning": (tau_ros_p95 + 0.020) > 0.050,
        }

    grid = np.arange(t0, t1, ts_grid)
    u_steer = np.interp(grid, t_drive, delta_cmd)
    u_speed = np.interp(grid, t_drive, v_cmd)
    y_vx = np.interp(grid, t_odom, vx_meas)
    y_curv = np.interp(grid, t_odom, omega_meas) / np.maximum(np.abs(y_vx), 0.5)

    max_shift = int(round(0.15 / ts_grid))

    def _xcorr_lag(sig_u: np.ndarray, sig_y: np.ndarray) -> float:
        su = sig_u - np.mean(sig_u)
        sy = sig_y - np.mean(sig_y)
        best_c = -1e9
        best_k = 0
        for k in range(0, max_shift + 1):
            a = su[: len(su) - k] if k > 0 else su
            b = sy[k:]
            denom = float(np.linalg.norm(a) * np.linalg.norm(b))
            if denom < 1e-9:
                continue
            c = float(np.dot(a, b)) / denom
            if c > best_c:
                best_c = c
                best_k = k
        return best_k * ts_grid

    tau_steer = _xcorr_lag(u_steer, y_curv)
    tau_speed = _xcorr_lag(u_speed, y_vx)
    # Use steer lag primarily (total command->response lag already includes actuator dead-time)
    tau_total = max(tau_steer, tau_ros_p95 + 0.5 * tau_steer)
    tau_total = float(np.clip(tau_total, 0.015, 0.120))

    return {
        "tau_ros_mean_ms": round(tau_ros_mean * 1e3, 2),
        "tau_ros_p95_ms": round(tau_ros_p95 * 1e3, 2),
        "tau_ros_max_ms": round(tau_ros_max * 1e3, 2),
        "tau_act_steer_ms": round(tau_steer * 1e3, 2),
        "tau_act_speed_ms": round(tau_speed * 1e3, 2),
        "recommended_t_delay_s": round(tau_total, 4),
        "soteria_cliff_warning": bool(tau_total > 0.050),
    }


# ---------------------------------------------------------------------------
# 3. ERPM & Steering Servo Calibration (SRC-150, SRC-151)
# ---------------------------------------------------------------------------
def calibrate_vesc_erpm_and_servo(
    t_odom: np.ndarray,
    vx_meas: np.ndarray,
    omega_meas: np.ndarray,
    t_core: Optional[np.ndarray],
    erpm_meas: Optional[np.ndarray],
    t_drive: np.ndarray,
    delta_cmd: np.ndarray,
    wheelbase: float,
) -> Dict[str, object]:
    out: Dict[str, object] = {}
    if t_core is not None and erpm_meas is not None and len(t_core) > 20:
        vx_i = np.interp(t_core, t_odom, vx_meas)
        mask = np.abs(vx_i) > 0.5
        if np.sum(mask) > 10:
            A = np.vstack([vx_i[mask], np.ones(np.sum(mask))]).T
            gain, offset = np.linalg.lstsq(A, erpm_meas[mask], rcond=None)[0]
            out["speed_to_erpm_gain"] = round(float(gain), 2)
            out["speed_to_erpm_offset"] = round(float(offset), 2)
    else:
        out["erpm_note"] = "Skipped (/sensors/core not present in bag)"

    # Low-speed kinematic steering check (0.8 <= vx <= 1.8 m/s)
    d_i = np.interp(t_odom, t_drive, delta_cmd)
    low_m = (vx_meas >= 0.8) & (vx_meas <= 1.8) & (np.abs(d_i) > 0.05)
    if np.sum(low_m) > 15:
        delta_kin = np.arctan(wheelbase * omega_meas[low_m] / vx_meas[low_m])
        A = np.vstack([delta_kin, np.ones(len(delta_kin))]).T
        s_gain, s_off = np.linalg.lstsq(A, d_i[low_m], rcond=None)[0]
        out["steer_cmd_vs_kin_gain"] = round(float(s_gain), 4)
        out["steer_cmd_vs_kin_offset_rad"] = round(float(s_off), 4)
        out["steer_asymmetry_warning"] = bool(abs(s_off) > 0.03 or abs(s_gain - 1.0) > 0.15)
    return out


# ---------------------------------------------------------------------------
# 4. Dikici et al. <1-min On-Track Pacejka SysID (SRC-075, arXiv:2411.17508)
# ---------------------------------------------------------------------------
def pacejka_fy(alpha: np.ndarray, B: float, C: float, D: float, E: float = 0.0) -> np.ndarray:
    ba = B * alpha
    return D * np.sin(C * np.arctan(ba - E * (ba - np.arctan(ba))))


def bicycle_step(
    vx: np.ndarray,
    vy: np.ndarray,
    omega: np.ndarray,
    delta: np.ndarray,
    params: Dict[str, float],
    m: float,
    iz: float,
    lf: float,
    lr: float,
    ts: float,
) -> Tuple[np.ndarray, np.ndarray]:
    vx_safe = np.maximum(vx, 0.5)
    alpha_f = delta - np.arctan((vy + lf * omega) / vx_safe)
    alpha_r = -np.arctan((vy - lr * omega) / vx_safe)
    fy_f = pacejka_fy(alpha_f, params["Bf"], params["Cf"], params["Df"], params.get("Ef", 0.0))
    fy_r = pacejka_fy(alpha_r, params["Br"], params["Cr"], params["Dr"], params.get("Er", 0.0))
    vy_next = vy + (1.0 / m) * (fy_r + fy_f * np.cos(delta) - m * vx_safe * omega) * ts
    om_next = omega + (1.0 / iz) * (fy_f * lf * np.cos(delta) - fy_r * lr) * ts
    return vy_next, om_next


class ResidualMLP482:
    """Exact Dikici et al. 4->8->2 LeakyReLU MLP (58 params) with full-batch Adam."""

    def __init__(self, seed: int = 42) -> None:
        rng = np.random.default_rng(seed)
        self.W1 = rng.normal(0.0, 0.1, size=(4, 8))
        self.b1 = np.zeros(8)
        self.W2 = rng.normal(0.0, 0.05, size=(8, 2))
        self.b2 = np.zeros(2)
        self.x_mean = np.zeros(4)
        self.x_std = np.ones(4)

    def forward(self, X: np.ndarray) -> np.ndarray:
        Xn = (X - self.x_mean) / self.x_std
        z1 = Xn @ self.W1 + self.b1
        h1 = np.where(z1 > 0.0, z1, 0.01 * z1)
        return h1 @ self.W2 + self.b2

    def fit(self, X: np.ndarray, Y: np.ndarray, lr: float = 5e-4, epochs: int = 250) -> None:
        self.x_mean = np.mean(X, axis=0)
        self.x_std = np.maximum(np.std(X, axis=0), 1e-3)
        Xn = (X - self.x_mean) / self.x_std
        n = float(len(X))

        params = [self.W1, self.b1, self.W2, self.b2]
        m_adam = [np.zeros_like(p) for p in params]
        v_adam = [np.zeros_like(p) for p in params]
        b1_a, b2_a, eps = 0.9, 0.999, 1e-8

        for ep in range(1, epochs + 1):
            z1 = Xn @ self.W1 + self.b1
            h1 = np.where(z1 > 0.0, z1, 0.01 * z1)
            pred = h1 @ self.W2 + self.b2
            err = (pred - Y) * (2.0 / n)

            gW2 = h1.T @ err
            gb2 = np.sum(err, axis=0)
            dh1 = err @ self.W2.T
            dz1 = dh1 * np.where(z1 > 0.0, 1.0, 0.01)
            gW1 = Xn.T @ dz1
            gb1 = np.sum(dz1, axis=0)

            grads = [gW1, gb1, gW2, gb2]
            for i, (p, g) in enumerate(zip(params, grads)):
                m_adam[i] = b1_a * m_adam[i] + (1.0 - b1_a) * g
                v_adam[i] = b2_a * v_adam[i] + (1.0 - b2_a) * (g * g)
                mh = m_adam[i] / (1.0 - b1_a ** ep)
                vh = v_adam[i] / (1.0 - b2_a ** ep)
                p -= lr * mh / (np.sqrt(vh) + eps)


def _evaluate_pacejka_metrics(
    vx: np.ndarray,
    vy: np.ndarray,
    omega: np.ndarray,
    delta: np.ndarray,
    params_prior: Dict[str, float],
    params_fitted: Dict[str, float],
    m: float,
    iz: float,
    lf: float,
    lr: float,
    ts: float,
) -> Dict[str, object]:
    """Evaluate 1-step & 10-step open-loop RMSE before vs. after SysID on a validation dataset."""
    if len(vx) > 20:
        sos = butter(2, 0.05, output="sos")
        vx_f = sosfiltfilt(sos, vx)
        vy_f = sosfiltfilt(sos, vy)
        om_f = sosfiltfilt(sos, omega)
        de_f = sosfiltfilt(sos, delta)
    else:
        vx_f, vy_f, om_f, de_f = vx.copy(), vy.copy(), omega.copy(), delta.copy()

    va = np.where(vx_f[:-1] > 1.0)[0]
    if len(va) < 15:
        return {"val_samples": int(len(va)), "fidelity_gate_pass": False, "note": "Insufficient active samples (<15)"}

    vy_p0, om_p0 = bicycle_step(vx_f[va], vy_f[va], om_f[va], de_f[va], params_prior, m, iz, lf, lr, ts)
    vy_p1, om_p1 = bicycle_step(vx_f[va], vy_f[va], om_f[va], de_f[va], params_fitted, m, iz, lf, lr, ts)
    vy_rmse_before = float(np.sqrt(np.mean((vy_f[va + 1] - vy_p0) ** 2)))
    vy_rmse_after = float(np.sqrt(np.mean((vy_f[va + 1] - vy_p1) ** 2)))
    om_rmse_before = float(np.sqrt(np.mean((om_f[va + 1] - om_p0) ** 2)))
    om_rmse_after = float(np.sqrt(np.mean((om_f[va + 1] - om_p1) ** 2)))

    ol_errs_before, ol_errs_after = [], []
    for start in va[::10]:
        if start + 10 >= len(vx_f):
            continue
        vy_b, om_b = vy_f[start], om_f[start]
        vy_a, om_a = vy_f[start], om_f[start]
        for step in range(10):
            k = start + step
            vy_b, om_b = [x[0] for x in bicycle_step(np.array([vx_f[k]]), np.array([vy_b]), np.array([om_b]), np.array([de_f[k]]), params_prior, m, iz, lf, lr, ts)]
            vy_a, om_a = [x[0] for x in bicycle_step(np.array([vx_f[k]]), np.array([vy_a]), np.array([om_a]), np.array([de_f[k]]), params_fitted, m, iz, lf, lr, ts)]
        ol_errs_before.append((om_f[start + 10] - om_b) ** 2)
        ol_errs_after.append((om_f[start + 10] - om_a) ** 2)

    ol_before = float(np.sqrt(np.mean(ol_errs_before))) if ol_errs_before else 0.0
    ol_after = float(np.sqrt(np.mean(ol_errs_after))) if ol_errs_after else 0.0
    gate_pass = bool(
        (om_rmse_after < 0.15)
        and (vy_rmse_after < 0.10)
        and (ol_after < ol_before)
    )
    return {
        "val_samples": int(len(va)),
        "one_step_vy_rmse_before": round(vy_rmse_before, 5),
        "one_step_vy_rmse_after": round(vy_rmse_after, 5),
        "one_step_omega_rmse_before": round(om_rmse_before, 5),
        "one_step_omega_rmse_after": round(om_rmse_after, 5),
        "open_loop_10step_omega_rmse_before": round(ol_before, 5),
        "open_loop_10step_omega_rmse_after": round(ol_after, 5),
        "fidelity_gate_pass": gate_pass,
    }


def run_dikici_pacejka_sysid(
    vx: np.ndarray,
    vy: np.ndarray,
    omega: np.ndarray,
    delta: np.ndarray,
    m: float,
    iz: float,
    lf: float,
    lr: float,
    ts: float = 0.02,
    n_iters: int = 6,
    use_full_train: bool = False,
) -> Tuple[Dict[str, float], Dict[str, float]]:
    """Run Dikici et al. iterative residual-MLP + virtual steady-state Pacejka fit."""
    # Zero-phase low-pass filter (Sec. III-C, butter(2, 0.05) + sosfiltfilt)
    if len(vx) > 20:
        sos = butter(2, 0.05, output="sos")
        vx_f = sosfiltfilt(sos, vx)
        vy_f = sosfiltfilt(sos, vy)
        om_f = sosfiltfilt(sos, omega)
        de_f = sosfiltfilt(sos, delta)
    else:
        vx_f, vy_f, om_f, de_f = vx.copy(), vy.copy(), omega.copy(), delta.copy()

    # Filter vx > 1.0 m/s and split 80/20 train/hold-out
    valid = vx_f[:-1] > 1.0
    if np.sum(valid) < 40:
        # Fallback steady-state mu_eff
        ay = np.abs(vx_f * om_f)
        mu_est = float(np.clip(np.percentile(ay, 95) / 9.81 if len(ay) else 0.72, 0.45, 1.05))
        D_half = 0.5 * mu_est * m * 9.81
        p = {"Bf": 6.0, "Cf": 1.4, "Df": D_half, "Br": 6.0, "Cr": 1.4, "Dr": D_half, "mu_eff": round(mu_est, 4)}
        return p, {"note": "Short bag fallback (<40 active samples)"}

    idx_v = np.where(valid)[0]
    if use_full_train:
        tr, va = idx_v, idx_v
    else:
        split = int(0.8 * len(idx_v))
        tr, va = idx_v[:split], idx_v[split:]

    # Symmetry augmentation on training set (Sec. III-C)
    vx_tr = np.concatenate([vx_f[tr], vx_f[tr]])
    vy_tr = np.concatenate([vy_f[tr], -vy_f[tr]])
    om_tr = np.concatenate([om_f[tr], -om_f[tr]])
    de_tr = np.concatenate([de_f[tr], -de_f[tr]])
    vy_tr_n = np.concatenate([vy_f[tr + 1], -vy_f[tr + 1]])
    om_tr_n = np.concatenate([om_f[tr + 1], -om_f[tr + 1]])

    # Nominal prior (MEDIUM mu ~ 0.72)
    L = lf + lr
    D_f0 = (lr / L) * 0.72 * m * 9.81
    D_r0 = (lf / L) * 0.72 * m * 9.81
    params = {"Bf": 6.0, "Cf": 1.45, "Df": D_f0, "Br": 6.0, "Cr": 1.45, "Dr": D_r0}

    # Pre-fit baseline RMSE on hold-out
    vy_p0, om_p0 = bicycle_step(vx_f[va], vy_f[va], om_f[va], de_f[va], params, m, iz, lf, lr, ts)
    vy_rmse_before = float(np.sqrt(np.mean((vy_f[va + 1] - vy_p0) ** 2)))
    om_rmse_before = float(np.sqrt(np.mean((om_f[va + 1] - om_p0) ** 2)))

    X_tr = np.column_stack([vx_tr, vy_tr, om_tr, de_tr])
    vx_sweep = float(np.clip(np.mean(vx_f[tr]), 2.0, 5.5))

    for it in range(n_iters):
        vy_hat, om_hat = bicycle_step(vx_tr, vy_tr, om_tr, de_tr, params, m, iz, lf, lr, ts)
        Y_res = np.column_stack([vy_tr_n - vy_hat, om_tr_n - om_hat])

        mlp = ResidualMLP482(seed=42 + it)
        mlp.fit(X_tr, Y_res, lr=5e-4, epochs=220)

        # Virtual steady-state ramp sweep (Sec. III-E.2): delta 0 -> 0.38 rad over 10s (500 steps)
        n_steps = 500
        deltas_s = np.linspace(0.0, 0.38, n_steps)
        vy_s, om_s = 0.0, 0.0
        af_list, ar_list, fyf_list, fyr_list = [], [], [], []
        for k in range(n_steps):
            dk = float(deltas_s[k])
            vy_n, om_n = bicycle_step(
                np.array([vx_sweep]), np.array([vy_s]), np.array([om_s]), np.array([dk]),
                params, m, iz, lf, lr, ts,
            )
            res = mlp.forward(np.array([[vx_sweep, vy_s, om_s, dk]]))[0]
            vy_s = float(np.clip(vy_n[0] + res[0], -2.5, 2.5))
            om_s = float(np.clip(om_n[0] + res[1], -8.0, 8.0))
            if k < 15:
                continue
            af = dk - math.atan((vy_s + lf * om_s) / vx_sweep)
            ar = -math.atan((vy_s - lr * om_s) / vx_sweep)
            if abs(af) <= 0.18 and abs(ar) <= 0.16:
                fyr = (m * lf / L) * vx_sweep * om_s
                fyf = (m * lr / L) * (vx_sweep * om_s / max(math.cos(dk), 0.5))
                af_list.append(af)
                ar_list.append(ar)
                fyf_list.append(fyf)
                fyr_list.append(fyr)

        if len(af_list) >= 20:
            af_arr = np.asarray(af_list)
            ar_arr = np.asarray(ar_list)
            fyf_arr = np.asarray(fyf_list)
            fyr_arr = np.asarray(fyr_list)

            res_f = least_squares(
                lambda q: pacejka_fy(af_arr, q[0], q[1], q[2]) - fyf_arr,
                x0=[params["Bf"], params["Cf"], params["Df"]],
                bounds=([3.5, 1.15, 0.35 * (lr / L) * m * 9.81], [18.0, 2.2, 1.25 * (lr / L) * m * 9.81]),
            )
            res_r = least_squares(
                lambda q: pacejka_fy(ar_arr, q[0], q[1], q[2]) - fyr_arr,
                x0=[params["Br"], params["Cr"], params["Dr"]],
                bounds=([3.5, 1.15, 0.35 * (lf / L) * m * 9.81], [18.0, 2.2, 1.25 * (lf / L) * m * 9.81]),
            )
            params["Bf"], params["Cf"], params["Df"] = [float(x) for x in res_f.x]
            params["Br"], params["Cr"], params["Dr"] = [float(x) for x in res_r.x]

    # Stage 2: Direct dynamic bicycle least-squares polish on the training transitions
    # using the Dikici virtual-ramp solution as warm-start (prevents MLP extrapolation bias
    # on dynamic trajectories while keeping physical Pacejka bounds).
    def _dyn_residual(q: np.ndarray) -> np.ndarray:
        cand = {
            "Bf": float(q[0]), "Cf": float(q[1]), "Df": float(q[2]),
            "Br": float(q[3]), "Cr": float(q[4]), "Dr": float(q[5]),
        }
        vy_h, om_h = bicycle_step(vx_tr, vy_tr, om_tr, de_tr, cand, m, iz, lf, lr, ts)
        # Weight vy and omega residuals comparably (~1:0.25 ratio by typical scale)
        return np.concatenate([(vy_tr_n - vy_h) / 0.1, (om_tr_n - om_h) / 0.4])

    lb = [3.5, 1.15, 0.35 * (lr / L) * m * 9.81, 3.5, 1.15, 0.35 * (lf / L) * m * 9.81]
    ub = [18.0, 2.2, 1.25 * (lr / L) * m * 9.81, 18.0, 2.2, 1.25 * (lf / L) * m * 9.81]
    x0 = np.clip(
        [params["Bf"], params["Cf"], params["Df"], params["Br"], params["Cr"], params["Dr"]],
        [v + 1e-6 for v in lb],
        [v - 1e-6 for v in ub],
    )
    res_dyn = least_squares(_dyn_residual, x0=x0, bounds=(lb, ub), loss="soft_l1", max_nfev=80)
    params["Bf"], params["Cf"], params["Df"], params["Br"], params["Cr"], params["Dr"] = [
        float(x) for x in res_dyn.x
    ]

    # Post-fit validation RMSE on hold-out
    vy_p1, om_p1 = bicycle_step(vx_f[va], vy_f[va], om_f[va], de_f[va], params, m, iz, lf, lr, ts)
    vy_rmse_after = float(np.sqrt(np.mean((vy_f[va + 1] - vy_p1) ** 2)))
    om_rmse_after = float(np.sqrt(np.mean((om_f[va + 1] - om_p1) ** 2)))

    # Multi-step (10-step = 0.20s) open-loop yaw-rate RMSE validation
    ol_errs_before, ol_errs_after = [], []
    p_prior = {"Bf": 6.0, "Cf": 1.45, "Df": D_f0, "Br": 6.0, "Cr": 1.45, "Dr": D_r0}
    for start in va[::10]:
        if start + 10 >= len(vx_f):
            continue
        vy_b, om_b = vy_f[start], om_f[start]
        vy_a, om_a = vy_f[start], om_f[start]
        for step in range(10):
            k = start + step
            vy_b, om_b = [x[0] for x in bicycle_step(np.array([vx_f[k]]), np.array([vy_b]), np.array([om_b]), np.array([de_f[k]]), p_prior, m, iz, lf, lr, ts)]
            vy_a, om_a = [x[0] for x in bicycle_step(np.array([vx_f[k]]), np.array([vy_a]), np.array([om_a]), np.array([de_f[k]]), params, m, iz, lf, lr, ts)]
        ol_errs_before.append((om_f[start + 10] - om_b) ** 2)
        ol_errs_after.append((om_f[start + 10] - om_a) ** 2)

    mu_eff = (params["Df"] + params["Dr"]) / (m * 9.81)
    params["mu_eff"] = round(float(mu_eff), 4)
    metrics = {
        "train_samples": int(len(tr)),
        "val_samples": int(len(va)),
        "one_step_vy_rmse_before": round(vy_rmse_before, 5),
        "one_step_vy_rmse_after": round(vy_rmse_after, 5),
        "one_step_omega_rmse_before": round(om_rmse_before, 5),
        "one_step_omega_rmse_after": round(om_rmse_after, 5),
        "open_loop_10step_omega_rmse_before": round(float(np.sqrt(np.mean(ol_errs_before))) if ol_errs_before else 0.0, 5),
        "open_loop_10step_omega_rmse_after": round(float(np.sqrt(np.mean(ol_errs_after))) if ol_errs_after else 0.0, 5),
    }
    return params, metrics


def export_pacejka_lut_csv(
    out_csv: str,
    params: Dict[str, float],
    m: float,
    iz: float,
    lf: float,
    lr: float,
) -> None:
    """Export steady-state a_y(delta, vx) lookup table matching LookupSteerAngle CSV format."""
    v_grid = np.linspace(0.5, 7.0, 65)
    d_grid = np.linspace(0.0, 0.40, 60)
    lut = np.zeros((len(d_grid) + 1, len(v_grid) + 1), dtype=np.float64)
    lut[0, 1:] = v_grid
    lut[1:, 0] = d_grid

    ts = 0.01
    for r, dk in enumerate(d_grid):
        for c, vk in enumerate(v_grid):
            vy, om = 0.0, 0.0
            for _ in range(150):
                vy_n, om_n = bicycle_step(
                    np.array([vk]), np.array([vy]), np.array([om]), np.array([dk]),
                    params, m, iz, lf, lr, ts,
                )
                vy = float(np.clip(vy_n[0], -3.0, 3.0))
                om = float(np.clip(om_n[0], -10.0, 10.0))
            lut[r + 1, c + 1] = vk * om

    np.savetxt(out_csv, lut, delimiter=",", fmt="%.18e")


def recommend_preset(mu_eff: float) -> str:
    if mu_eff < 0.63:
        return "SLIPPERY"
    if mu_eff < 0.81:
        return "MEDIUM"
    return "GRIPPY"


def _extract_resampled_bag_signals(bag_dir: str, lag_s: float = 0.0, ts: float = 0.02):
    bag_data = load_ros2_bag(bag_dir)
    drive_topic, drive_msgs = _pick_first_nonempty(bag_data, ["/drive", "/vesc/high_level/ackermann_cmd_mux/input/nav_1"])
    odom_topic, odom_msgs = _pick_first_nonempty(bag_data, ["/car_state/odom", "/ego_racecar/odom", "/odom"])
    if not drive_msgs or not odom_msgs:
        raise RuntimeError(f"Bag {bag_dir} missing required drive ({drive_topic}) or odom ({odom_topic}) messages.")
    t_drive = np.array([m[0] for m in drive_msgs], dtype=np.float64)
    delta_cmd = np.array([m[2].drive.steering_angle for m in drive_msgs], dtype=np.float64)
    t_odom = np.array([m[0] for m in odom_msgs], dtype=np.float64)
    vx_meas = np.array([m[2].twist.twist.linear.x for m in odom_msgs], dtype=np.float64)
    vy_meas = np.array([m[2].twist.twist.linear.y for m in odom_msgs], dtype=np.float64)
    omega_meas = np.array([m[2].twist.twist.angular.z for m in odom_msgs], dtype=np.float64)
    t0 = max(float(t_drive[0]), float(t_odom[0]))
    t1 = min(float(t_drive[-1]), float(t_odom[-1]))
    grid = np.arange(t0, t1, ts)
    return (
        np.interp(grid, t_odom, vx_meas),
        np.interp(grid, t_odom, vy_meas),
        np.interp(grid, t_odom, omega_meas),
        np.interp(grid - lag_s, t_drive, delta_cmd),
    )


def _find_repo_root() -> Path:
    curr = Path(__file__).resolve().parent
    for p in [curr] + list(curr.parents):
        if (p / "src" / "race_bringup").is_dir():
            return p
    return Path.cwd()


def apply_sysid_to_orin1(
    target_root: Path,
    lut_src_csv: str,
    mu_eff: float,
    t_delay_s: float,
) -> Dict[str, str]:
    """Safely install SysID LUT & update ORIN1/l1_params.yaml with .bak backups."""
    target_root = Path(target_root)
    l1_path = target_root / "src" / "race_bringup" / "config" / "ORIN1" / "l1_params.yaml"
    lut_dir = target_root / "src" / "control" / "steering_lookup" / "cfg"
    if not l1_path.is_file():
        raise FileNotFoundError(f"Missing ORIN1 l1_params.yaml: {l1_path}")
    if not lut_dir.is_dir():
        raise FileNotFoundError(f"Missing steering_lookup cfg dir: {lut_dir}")

    # Create .bak backups before modifying anything
    l1_bak = l1_path.with_name(l1_path.name + ".bak")
    shutil.copy2(l1_path, l1_bak)

    lut_dst = lut_dir / "ORIN1_sysid_pacejka_lookup_table.csv"
    lut_bak_str = ""
    if lut_dst.exists() or lut_dst.is_symlink():
        lut_bak = lut_dst.with_name(lut_dst.name + ".bak")
        shutil.copy2(lut_dst, lut_bak)
        lut_bak_str = str(lut_bak)
    shutil.copy2(lut_src_csv, lut_dst)

    updates = {
        "LU_table": '"ORIN1_sysid_pacejka"',
        "lattice_mu_eff": f"{float(mu_eff):.3f}",
        "lattice_t_delay": f"{float(t_delay_s):.4f}",
        "mppi_mu_eff": f"{float(mu_eff):.3f}",
        "mppi_t_delay": f"{float(t_delay_s):.4f}",
    }
    text = l1_path.read_text()
    lines = text.splitlines(keepends=True)
    updated_keys = set()
    new_lines = []
    for line in lines:
        replaced = False
        for key, val in updates.items():
            m = re.match(rf"^(\s*){re.escape(key)}\s*:.*?(?=\s+#|\r?\n|$)(.*)$", line.rstrip("\r\n"))
            if m:
                eol = "\n" if line.endswith("\n") else ""
                indent, tail = m.group(1), m.group(2)
                new_lines.append(f"{indent}{key}: {val}{tail}{eol}")
                updated_keys.add(key)
                replaced = True
                break
        if not replaced:
            new_lines.append(line)

    missing_keys = [k for k in updates if k not in updated_keys]
    if missing_keys:
        out_lines = []
        inserted = False
        for line in new_lines:
            out_lines.append(line)
            if not inserted and re.match(r"^\s*ros__parameters\s*:\s*(#.*)?$", line.rstrip("\r\n")):
                for k in missing_keys:
                    out_lines.append(f"    {k}: {updates[k]}\n")
                inserted = True
        if not inserted:
            raise ValueError(f"Could not find 'ros__parameters:' section in {l1_path}")
        new_lines = out_lines

    l1_path.write_text("".join(new_lines))

    # Re-parse YAML to assert valid syntax and exact written values
    parsed = yaml.safe_load(l1_path.read_text())
    rp = parsed["controller"]["ros__parameters"]
    assert rp["LU_table"] == "ORIN1_sysid_pacejka"
    assert abs(float(rp["lattice_mu_eff"]) - round(float(mu_eff), 3)) < 1e-6
    assert abs(float(rp["lattice_t_delay"]) - round(float(t_delay_s), 4)) < 1e-6
    assert abs(float(rp["mppi_mu_eff"]) - round(float(mu_eff), 3)) < 1e-6
    assert abs(float(rp["mppi_t_delay"]) - round(float(t_delay_s), 4)) < 1e-6

    return {
        "l1_params": str(l1_path),
        "l1_params_bak": str(l1_bak),
        "lut_csv": str(lut_dst),
        "lut_csv_bak": lut_bak_str,
    }


def _run_synthetic_self_test(out_dir: str, wheelbase: float, m: float, iz: float) -> int:
    """Generate separate synthetic train + unseen validation bags (mu=0.58, 40ms lag) and verify fidelity gate."""
    ts = 0.02
    n = 1500
    t = np.arange(n) * ts
    lf = wheelbase * 0.52
    lr = wheelbase - lf
    L = lf + lr
    true_mu = 0.58
    true_p = {
        "Bf": 7.5, "Cf": 1.5, "Df": (lr / L) * true_mu * m * 9.81,
        "Br": 7.5, "Cr": 1.5, "Dr": (lf / L) * true_mu * m * 9.81,
    }
    prior_p = {
        "Bf": 6.0, "Cf": 1.45, "Df": (lr / L) * 0.72 * m * 9.81,
        "Br": 6.0, "Cr": 1.45, "Dr": (lf / L) * 0.72 * m * 9.81,
    }

    def _sim_bag(seed: int, freq1: float, freq2: float):
        vx = 3.2 + 0.8 * np.sin(0.5 * t)
        delta_cmd = 0.24 * np.sin(freq1 * t) + 0.09 * np.sin(freq2 * t)
        delta_delayed = np.roll(delta_cmd, 2)
        delta_delayed[:2] = 0.0
        vy = np.zeros(n)
        omega = np.zeros(n)
        rng = np.random.default_rng(seed)
        for k in range(n - 1):
            vy_n, om_n = bicycle_step(
                np.array([vx[k]]), np.array([vy[k]]), np.array([omega[k]]), np.array([delta_delayed[k]]),
                true_p, m, iz, lf, lr, ts,
            )
            vy[k + 1] = vy_n[0] + rng.normal(0.0, 0.004)
            omega[k + 1] = om_n[0] + rng.normal(0.0, 0.015)
        return vx, vy, omega, delta_cmd, delta_delayed

    vx_tr, vy_tr, om_tr, dcmd_tr, ddel_tr = _sim_bag(seed=7, freq1=1.1, freq2=2.7)
    vx_va, vy_va, om_va, _, ddel_va = _sim_bag(seed=99, freq1=0.85, freq2=2.1)

    delay_info = estimate_soteria_delay(t, dcmd_tr, vx_tr, t, vx_tr, om_tr, t - 0.012)
    fitted, metrics = run_dikici_pacejka_sysid(vx_tr, vy_tr, om_tr, ddel_tr, m, iz, lf, lr, ts=ts, n_iters=6, use_full_train=True)
    val_fidelity = _evaluate_pacejka_metrics(vx_va, vy_va, om_va, ddel_va, prior_p, fitted, m, iz, lf, lr, ts)
    os.makedirs(out_dir, exist_ok=True)
    lut_path = os.path.join(out_dir, "ORIN1_sysid_pacejka_lookup_table.csv")
    export_pacejka_lut_csv(lut_path, fitted, m, iz, lf, lr)
    preset = recommend_preset(fitted["mu_eff"])

    print(json.dumps({
        "mode": "synthetic_self_test",
        "true_mu": true_mu,
        "fitted": fitted,
        "recommended_preset": preset,
        "delay": delay_info,
        "train_metrics": metrics,
        "val_bag_fidelity": val_fidelity,
        "lut_csv": lut_path,
    }, indent=2))
    gate_str = "PASS" if val_fidelity["fidelity_gate_pass"] else "FAIL"
    print(f"\nSIM-VS-REAL FIDELITY GATE: {gate_str}")
    assert abs(fitted["mu_eff"] - true_mu) < 0.08, f"mu_eff error too large: {fitted['mu_eff']} vs {true_mu}"
    assert preset == "SLIPPERY", f"Expected SLIPPERY preset, got {preset}"
    assert val_fidelity["fidelity_gate_pass"], f"Unseen val_bag_fidelity gate failed: {val_fidelity}"
    assert os.path.exists(lut_path) and os.path.getsize(lut_path) > 1000
    # Verify apply_sysid_to_orin1() against a temp copy (never mutates real repo)
    real_root = _find_repo_root()
    with tempfile.TemporaryDirectory() as tmpdir:
        tmp_root = Path(tmpdir)
        tmp_l1_dir = tmp_root / "src" / "race_bringup" / "config" / "ORIN1"
        tmp_lut_dir = tmp_root / "src" / "control" / "steering_lookup" / "cfg"
        tmp_l1_dir.mkdir(parents=True)
        tmp_lut_dir.mkdir(parents=True)
        shutil.copy2(real_root / "src" / "race_bringup" / "config" / "ORIN1" / "l1_params.yaml", tmp_l1_dir / "l1_params.yaml")
        applied = apply_sysid_to_orin1(tmp_root, lut_path, fitted["mu_eff"], delay_info["recommended_t_delay_s"])
        assert Path(applied["l1_params_bak"]).is_file()
        assert Path(applied["lut_csv"]).is_file() and Path(applied["lut_csv"]).stat().st_size > 1000
        tmp_rp = yaml.safe_load(Path(applied["l1_params"]).read_text())["controller"]["ros__parameters"]
        assert tmp_rp["LU_table"] == "ORIN1_sysid_pacejka"
        assert abs(float(tmp_rp["lattice_mu_eff"]) - round(fitted["mu_eff"], 3)) < 1e-6
    print("[PASS] Synthetic SysID + unseen val-bag fidelity gate + --apply tempdir check verified!")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="Day-1 ROS 2 Bag SysID Fitter (Dikici Pacejka + Soteria Delay)")
    ap.add_argument("bag_dir", nargs="?", help="Path to ROS 2 training bag directory")
    ap.add_argument("--val-bag", default="", help="Optional unseen ROS 2 validation bag for hold-out Sim-vs-Real fidelity gate")
    ap.add_argument("--out-dir", default="out/sysid", help="Output directory for LUT CSV, YAML, and JSON report")
    ap.add_argument("--wheelbase", type=float, default=0.300, help="Vehicle wheelbase [m] (ORIN1=0.300)")
    ap.add_argument("--mass", type=float, default=3.47, help="Vehicle mass [kg]")
    ap.add_argument("--iz", type=float, default=0.04712, help="Vehicle yaw inertia Iz [kg*m^2]")
    ap.add_argument("--apply", action="store_true", help="Apply fitted LUT & params to ORIN1 (requires --val-bag PASS)")
    ap.add_argument("--apply-target-dir", default="", help="Optional repo root override for --apply")
    ap.add_argument("--synthetic-test", action="store_true", help="Run built-in synthetic ground-truth validation")
    args = ap.parse_args()

    if args.synthetic_test:
        return _run_synthetic_self_test(args.out_dir, args.wheelbase, args.mass, args.iz)

    if not args.bag_dir or not os.path.exists(args.bag_dir):
        print("Error: valid bag_dir required (or pass --synthetic-test).", file=sys.stderr)
        return 2

    bag_data = load_ros2_bag(args.bag_dir)
    drive_topic, drive_msgs = _pick_first_nonempty(bag_data, ["/drive", "/vesc/high_level/ackermann_cmd_mux/input/nav_1"])
    odom_topic, odom_msgs = _pick_first_nonempty(bag_data, ["/car_state/odom", "/ego_racecar/odom", "/odom"])
    _, scan_msgs = _pick_first_nonempty(bag_data, ["/scan"])
    _, core_msgs = _pick_first_nonempty(bag_data, ["/sensors/core", "/vesc/sensors/core"])

    if not drive_msgs or not odom_msgs:
        print(f"Error: bag missing required drive ({drive_topic}) or odom ({odom_topic}) messages.", file=sys.stderr)
        return 1

    t_drive = np.array([m[0] for m in drive_msgs], dtype=np.float64)
    delta_cmd = np.array([m[2].drive.steering_angle for m in drive_msgs], dtype=np.float64)
    v_cmd = np.array([m[2].drive.speed for m in drive_msgs], dtype=np.float64)

    t_odom = np.array([m[0] for m in odom_msgs], dtype=np.float64)
    vx_meas = np.array([m[2].twist.twist.linear.x for m in odom_msgs], dtype=np.float64)
    vy_meas = np.array([m[2].twist.twist.linear.y for m in odom_msgs], dtype=np.float64)
    omega_meas = np.array([m[2].twist.twist.angular.z for m in odom_msgs], dtype=np.float64)
    t_scan = np.array([m[0] for m in scan_msgs], dtype=np.float64) if scan_msgs else None

    t_core = np.array([m[0] for m in core_msgs], dtype=np.float64) if core_msgs else None
    erpm_meas = np.array([m[2].state.speed for m in core_msgs], dtype=np.float64) if core_msgs else None

    delay_info = estimate_soteria_delay(t_drive, delta_cmd, v_cmd, t_odom, vx_meas, omega_meas, t_scan)
    vesc_info = calibrate_vesc_erpm_and_servo(
        t_odom, vx_meas, omega_meas, t_core, erpm_meas, t_drive, delta_cmd, args.wheelbase
    )

    # Resample to uniform Ts = 0.02s (50 Hz) aligned by estimated steer lag
    t0 = max(float(t_drive[0]), float(t_odom[0]))
    t1 = min(float(t_drive[-1]), float(t_odom[-1]))
    ts = 0.02
    grid = np.arange(t0, t1, ts)
    lag_s = delay_info["tau_act_steer_ms"] * 1e-3
    vx_g = np.interp(grid, t_odom, vx_meas)
    vy_g = np.interp(grid, t_odom, vy_meas)
    om_g = np.interp(grid, t_odom, omega_meas)
    de_g = np.interp(grid - lag_s, t_drive, delta_cmd)

    lf = args.wheelbase * 0.52
    lr = args.wheelbase - lf
    L = lf + lr
    has_val_bag = bool(args.val_bag and os.path.exists(args.val_bag))
    fitted, metrics = run_dikici_pacejka_sysid(
        vx_g, vy_g, om_g, de_g, args.mass, args.iz, lf, lr, ts=ts, n_iters=6, use_full_train=has_val_bag
    )
    val_bag_fidelity = None
    if has_val_bag:
        prior_p = {
            "Bf": 6.0, "Cf": 1.45, "Df": (lr / L) * 0.72 * args.mass * 9.81,
            "Br": 6.0, "Cr": 1.45, "Dr": (lf / L) * 0.72 * args.mass * 9.81,
        }
        vx_v, vy_v, om_v, de_v = _extract_resampled_bag_signals(args.val_bag, lag_s=lag_s, ts=ts)
        val_bag_fidelity = _evaluate_pacejka_metrics(vx_v, vy_v, om_v, de_v, prior_p, fitted, args.mass, args.iz, lf, lr, ts)
    preset = recommend_preset(fitted["mu_eff"])

    os.makedirs(args.out_dir, exist_ok=True)
    lut_path = os.path.join(args.out_dir, "ORIN1_sysid_pacejka_lookup_table.csv")
    export_pacejka_lut_csv(lut_path, fitted, args.mass, args.iz, lf, lr)

    yaml_snippet = (
        f"# Recommended Day-1 SysID Overrides (from {Path(args.bag_dir).name})\n"
        f"# Digital-Twin Preset: make pitlane REALISTIC=true PRESET={preset} MU={fitted['mu_eff']:.2f}\n"
        f"controller:\n"
        f"  ros__parameters:\n"
        f"    LU_table: \"ORIN1_sysid_pacejka\"\n"
        f"    lattice_mu_eff: {fitted['mu_eff']:.3f}\n"
        f"    lattice_t_delay: {delay_info['recommended_t_delay_s']:.4f}\n"
        f"    mppi_mu_eff: {fitted['mu_eff']:.3f}\n"
        f"    mppi_t_delay: {delay_info['recommended_t_delay_s']:.4f}\n"
    )
    yaml_path = os.path.join(args.out_dir, "sysid_recommended_params.yaml")
    with open(yaml_path, "w") as f:
        f.write(yaml_snippet)

    report = {
        "bag_dir": args.bag_dir,
        "val_bag": args.val_bag or None,
        "topics": {"drive": drive_topic, "odom": odom_topic},
        "vehicle": {"wheelbase": args.wheelbase, "mass": args.mass, "iz": args.iz},
        "soteria_delay": delay_info,
        "vesc_calibration": vesc_info,
        "pacejka_fit": fitted,
        "validation_metrics": metrics,
        "val_bag_fidelity": val_bag_fidelity,
        "recommended_sim_preset": preset,
        "outputs": {"lut_csv": lut_path, "yaml_snippet": yaml_path},
    }
    report_path = os.path.join(args.out_dir, "sysid_report.json")
    with open(report_path, "w") as f:
        json.dump(report, f, indent=2)

    print(json.dumps(report, indent=2))
    if val_bag_fidelity is not None:
        gate_str = "PASS" if val_bag_fidelity.get("fidelity_gate_pass") else "FAIL"
        print(f"\nSIM-VS-REAL FIDELITY GATE: {gate_str}")
    if delay_info["soteria_cliff_warning"]:
        print(
            f"[WARNING] Total delay {delay_info['recommended_t_delay_s']*1e3:.1f} ms exceeds Soteria 50 ms cliff!",
            file=sys.stderr,
        )
    if args.apply:
        if val_bag_fidelity is None or val_bag_fidelity.get("fidelity_gate_pass") is not True:
            print(
                "[REFUSED] --apply requires --val-bag with SIM-VS-REAL FIDELITY GATE: PASS",
                file=sys.stderr,
            )
            return 3
        target_root = Path(args.apply_target_dir) if args.apply_target_dir else _find_repo_root()
        applied = apply_sysid_to_orin1(
            target_root,
            lut_path,
            fitted["mu_eff"],
            delay_info["recommended_t_delay_s"],
        )
        print(f"[APPLIED] Updated ORIN1 config & Pacejka LUT: {json.dumps(applied)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
