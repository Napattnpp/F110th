"""Analytical 1-step LiDAR-CBF Safety Shield (<0.3 ms/tick) for F1TENTH.

Operates directly on raw /scan (ignoring inf/nan dropouts & chassis OBB) so
the vehicle stays protected against AMCL pose jumps and unmapped static obstacles.
"""

import math
from typing import Tuple

import numpy as np


class LiDARCBFShield:
    """Analytical discrete-time CBF safety filter on raw 2D LiDAR scans."""

    def __init__(
        self,
        wheelbase: float = 0.33,
        max_steer: float = 0.40,
        t_delay: float = 0.045,
        dt_shield: float = 0.10,
        h_margin: float = 0.18,
        cbf_alpha: float = 0.48,
        chassis_x_min: float = -0.25,
        chassis_x_max: float = 0.08,
        chassis_y_half: float = 0.18,
    ) -> None:
        self.wheelbase = float(wheelbase)
        self.max_steer = float(max_steer)
        self.dt_pred = float(t_delay) + float(dt_shield)
        self.h_margin = float(h_margin)
        self.cbf_alpha = float(cbf_alpha)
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

    def filter(
        self,
        speed_cmd: float,
        steer_cmd: float,
        speed_now: float,
        scan,
    ) -> Tuple[float, float]:
        """Return CBF-filtered (speed, steer); untouched when 1-step clearance is safe."""
        if scan is None or len(scan.ranges) == 0 or speed_cmd <= 0.0:
            return float(speed_cmd), float(steer_cmd)

        ranges = np.asarray(scan.ranges, dtype=np.float64)
        n = len(ranges)
        angle_min = float(getattr(scan, "angle_min", -2.3561945))
        angle_max = float(getattr(scan, "angle_max", 2.3561945))
        angles, cos_a, sin_a = self._get_trig(n, angle_min, angle_max)

        # Restrict to front hemisphere [-95 deg, +95 deg] and finite valid returns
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

        # Fast 3-point median filter on valid ranges to reject isolated LiDAR noise spikes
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

        # Chassis OBB self-filter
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

        # Current minimum body clearance in front bumper corridor (+/- 26 deg)
        front_mask = np.abs(a_v) <= 0.45
        if not np.any(front_mask):
            return float(speed_cmd), float(steer_cmd)

        h_now = float(np.min(r_med[front_mask])) - self.h_margin

        # Predict 1-step forward body position over t_delay + dt_shield
        v_eff = max(float(speed_now or 0.0), float(speed_cmd))
        dt = self.dt_pred
        d_yaw = (v_eff / self.wheelbase) * math.tan(steer_cmd) * dt
        half_dyaw = 0.5 * d_yaw
        x_next = v_eff * math.cos(half_dyaw) * dt
        y_next = v_eff * math.sin(half_dyaw) * dt

        # Check predicted clearance against forward-cone points (avoid false braking on side-passed obstacles)
        fwd_cone = np.abs(a_v) <= 0.95
        d_next = np.hypot(px[fwd_cone] - x_next, py[fwd_cone] - y_next)
        h_next = float(np.min(d_next)) - self.h_margin

        # Discrete-Time CBF condition: h_{t+1} >= (1 - alpha) * h_t
        cbf_floor = (1.0 - self.cbf_alpha) * max(0.0, h_now)
        if h_next >= cbf_floor and h_next >= 0.0:
            return float(speed_cmd), float(steer_cmd)

        # Violation: smoothly taper speed to satisfy barrier
        safe_v = max(0.0, (max(0.0, h_now) - 0.02) / max(dt, 1e-3))
        out_speed = min(float(speed_cmd), safe_v)
        out_steer = float(steer_cmd)

        # Steer actively toward wider open side when facing an obstacle straight ahead
        if h_now < 0.45:
            left_m = (a_v >= 0.22) & (a_v <= 1.25)
            right_m = (a_v <= -0.22) & (a_v >= -1.25)
            left_clr = float(np.min(r_med[left_m])) if np.any(left_m) else 2.0
            right_clr = float(np.min(r_med[right_m])) if np.any(right_m) else 2.0
            if abs(left_clr - right_clr) > 0.06:
                nudge = 0.18 if left_clr > right_clr else -0.18
                out_steer = max(-self.max_steer, min(self.max_steer, out_steer + nudge))

        return float(out_speed), float(out_steer)
