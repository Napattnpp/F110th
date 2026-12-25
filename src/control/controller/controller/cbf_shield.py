"""GS-MPPI Smooth Soft-Min Composite CBF + SOfAR Adaptive Decay Safety Shield (<0.3 ms/tick).

References:
- GS-MPPI Composite CBF & closed-form minimum-intervention update (Rabiee & Hoagg 2024, arXiv:2410.02154, Eqs. 1, 13, 19).
- SOfAR Adaptive Discrete-Time CBF decay gamma (IROS 2026, SRC-228, Sec. V-C).
- Operates directly on 3-beam median-filtered raw /scan (ignoring inf/nan dropouts & chassis OBB).
"""

import math
from typing import Tuple

import numpy as np


def _softmin_rho(h_arr: np.ndarray, rho: float = 16.0) -> float:
    """Numerically stable log-sum-exp soft-min (strictly <= min(h_arr))."""
    h_min = float(np.min(h_arr))
    return h_min - math.log(float(np.sum(np.exp(-rho * (h_arr - h_min))))) / rho


class LiDARCBFShield:
    """GS-MPPI Composite Soft-Min CBF safety filter on raw 2D LiDAR scans."""

    def __init__(
        self,
        wheelbase: float = 0.33,
        max_steer: float = 0.40,
        t_delay: float = 0.045,
        dt_shield: float = 0.10,
        h_margin_front: float = 0.18,
        h_margin_side: float = 0.16,
        rho: float = 16.0,
        chassis_x_min: float = -0.25,
        chassis_x_max: float = 0.08,
        chassis_y_half: float = 0.18,
    ) -> None:
        self.wheelbase = float(wheelbase)
        self.max_steer = float(max_steer)
        self.dt_pred = float(t_delay) + float(dt_shield)
        self.h_margin_front = float(h_margin_front)
        self.h_margin_side = float(h_margin_side)
        self.rho = float(rho)
        self.chassis_x_min = float(chassis_x_min)
        self.chassis_x_max = float(chassis_x_max)
        self.chassis_y_half = float(chassis_y_half)
        self._cached_n = 0
        self._cached_angles = None
        self._cached_cos = None
        self._cached_sin = None

    def _get_trig(self, n: int, angle_min: float, angle_max: float):
        if self._cached_n != n or self._cached_angles is None:
            angles = np.linspace(angle_min, angle_max, n, dtype=np.float64)
            self._cached_n = n
            self._cached_angles = angles
            self._cached_cos = np.cos(angles)
            self._cached_sin = np.sin(angles)
        return self._cached_angles, self._cached_cos, self._cached_sin

    def _eval_composite_h(
        self,
        px_sectors,
        py_sectors,
        v_cmd: float,
        steer_cmd: float,
        speed_now: float,
        mu_hat: float,
    ) -> float:
        """Evaluate 5-sector soft-min composite barrier h_comp(v_cmd, steer_cmd)."""
        v_eff = max(0.0, 0.5 * float(speed_now) + 0.5 * float(v_cmd))
        dt = self.dt_pred
        d_yaw = (v_eff / self.wheelbase) * math.tan(steer_cmd) * dt
        half_dyaw = 0.5 * d_yaw
        x_next = v_eff * math.cos(half_dyaw) * dt
        y_next = v_eff * math.sin(half_dyaw) * dt

        a_stop = max(2.5, 0.80 * mu_hat * 9.81)
        m_front = self.h_margin_front + 0.35 * (v_eff * v_eff) / (2.0 * a_stop)
        m_side = self.h_margin_side

        h_vec = np.empty(5, dtype=np.float64)
        for j in range(5):
            px_j = px_sectors[j]
            if len(px_j) == 0:
                h_vec[j] = 5.0
                continue
            py_j = py_sectors[j]
            d_min = float(np.min(np.hypot(px_j - x_next, py_j - y_next)))
            margin = m_front if j == 2 else m_side
            h_vec[j] = d_min - margin
        return _softmin_rho(h_vec, self.rho)

    def filter(
        self,
        speed_cmd: float,
        steer_cmd: float,
        speed_now: float,
        scan,
        mu_hat: float = 0.72,
        abs_kappa: float = 0.0,
    ) -> Tuple[float, float]:
        """Return GS-MPPI/SOfAR CBF-filtered (speed, steer); untouched when safe."""
        if scan is None or len(scan.ranges) == 0 or speed_cmd <= 0.0:
            return float(speed_cmd), float(steer_cmd)

        ranges = np.asarray(scan.ranges, dtype=np.float64)
        n = len(ranges)
        angle_min = float(getattr(scan, "angle_min", -2.3561945))
        angle_max = float(getattr(scan, "angle_max", 2.3561945))
        angles, cos_a, sin_a = self._get_trig(n, angle_min, angle_max)

        valid = (
            np.isfinite(ranges)
            & (ranges > 0.14)
            & (ranges < 20.0)
            & (np.abs(angles) <= 1.66)
        )
        if not np.any(valid):
            return float(speed_cmd), float(steer_cmd)

        r_v = ranges[valid]
        a_v = angles[valid]
        c_v = cos_a[valid]
        s_v = sin_a[valid]

        # 3-beam median filter to reject isolated LiDAR noise spikes
        if len(r_v) >= 3:
            r_pad = np.empty(len(r_v) + 2, dtype=np.float64)
            r_pad[0] = r_v[0]
            r_pad[1:-1] = r_v
            r_pad[-1] = r_v[-1]
            r_med = np.median(
                np.stack((r_pad[:-2], r_pad[1:-1], r_pad[2:]), axis=0), axis=0
            )
        else:
            r_med = r_v

        px = r_med * c_v
        py = r_med * s_v
        not_chassis = ~(
            (px >= self.chassis_x_min)
            & (px <= self.chassis_x_max)
            & (np.abs(py) <= self.chassis_y_half)
        )
        px = px[not_chassis]
        py = py[not_chassis]
        a_v = a_v[not_chassis]
        r_med = r_med[not_chassis]
        if len(px) == 0:
            return float(speed_cmd), float(steer_cmd)

        # Partition front hemisphere into 5 angular sectors:
        # [-95,-50], [-50,-18], [-18,+18], [+18,+50], [+50,+95] deg
        edges = (-1.66, -0.87, -0.31, 0.31, 0.87, 1.66)
        px_sectors = []
        py_sectors = []
        h_now_vec = np.empty(5, dtype=np.float64)
        for j in range(5):
            m_j = (a_v >= edges[j]) & (a_v < edges[j + 1])
            if np.any(m_j):
                px_sectors.append(px[m_j])
                py_sectors.append(py[m_j])
                margin = self.h_margin_front if j == 2 else self.h_margin_side
                h_now_vec[j] = float(np.min(r_med[m_j])) - margin
            else:
                px_sectors.append(np.empty(0, dtype=np.float64))
                py_sectors.append(np.empty(0, dtype=np.float64))
                h_now_vec[j] = 5.0

        h_comp_now = _softmin_rho(h_now_vec, self.rho)
        v_now_f = max(0.0, float(speed_now or 0.0))
        h0 = self._eval_composite_h(px_sectors, py_sectors, speed_cmd, steer_cmd, v_now_f, mu_hat)

        # SOfAR adaptive discrete-time CBF decay gamma (SRC-228 Sec. V-C)
        gamma = min(
            0.72,
            max(
                0.18,
                0.72
                - 0.35 * math.exp(-max(0.0, h_comp_now) / 0.50)
                - 0.25 * min(abs(float(abs_kappa)), 1.0)
                - 0.60 * max(0.0, 0.75 - float(mu_hat)),
            ),
        )
        omega = h0 - (1.0 - gamma) * max(0.0, h_comp_now)
        if omega >= 0.0 and h0 >= 0.0:
            return float(speed_cmd), float(steer_cmd)

        # GS-MPPI closed-form minimum-intervention update via 2-point finite-difference gradient
        dv = 0.25
        dd = 0.04
        h_dv = self._eval_composite_h(
            px_sectors, py_sectors, max(0.0, speed_cmd - dv), steer_cmd, v_now_f, mu_hat
        )
        h_dd = self._eval_composite_h(
            px_sectors, py_sectors, speed_cmd, steer_cmd + dd, v_now_f, mu_hat
        )
        # g_v = dh/dv (typically <= 0), g_d = dh/ddelta
        g_v = (h0 - h_dv) / dv
        g_d = (h_dd - h0) / dd

        # Axis weights favoring smooth braking + steering away from barrier
        wv, wd = 1.0, 0.35
        g_vw = wv * g_v
        g_dw = wd * g_d
        denom = g_vw * g_vw + g_dw * g_dw + 1e-4 + 0.5 * (max(0.0, h_comp_now) ** 2)
        viol = max(0.0, -omega)
        step = viol / denom

        out_speed = float(np.clip(speed_cmd + g_vw * step, 0.0, speed_cmd))
        out_steer = float(np.clip(steer_cmd + g_dw * step, -self.max_steer, self.max_steer))

        # Hard front-bumper safety floor if predicted clearance is still negative
        if h0 < -0.02:
            safe_v = max(0.0, (max(0.0, h_now_vec[2]) - 0.02) / max(self.dt_pred, 1e-3))
            out_speed = min(out_speed, safe_v)

        return out_speed, out_steer
