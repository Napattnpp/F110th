"""LP-MPPI (Low-Pass Model Predictive Path Integral) controller for F1TENTH racing.

Unifies local obstacle avoidance and trajectory tracking into a single
Numba-accelerated sampling-based MPC loop using global raceline geometry,
track boundaries, and propagated dynamic/static obstacles.
"""

import math
from typing import Optional, Tuple

from numba import njit, prange
import numpy as np


@njit(cache=True)
def _wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


@njit(cache=True, parallel=True)
def _mppi_rollout_numba(
    x0: float,
    y0: float,
    yaw0: float,
    v0: float,
    u_nom: np.ndarray,
    noise_eps: np.ndarray,
    wp_x: np.ndarray,
    wp_y: np.ndarray,
    wp_psi: np.ndarray,
    wp_v: np.ndarray,
    wp_dl: np.ndarray,
    wp_dr: np.ndarray,
    wp_kappa: np.ndarray,
    start_idx: int,
    obs_traj: np.ndarray,
    dt: float,
    wheelbase: float,
    max_steer: float,
    min_speed: float,
    max_speed: float,
    car_radius: float,
) -> np.ndarray:
    """Evaluate K noisy control rollouts in parallel and return total costs."""
    K = noise_eps.shape[0]
    N = noise_eps.shape[1]
    n_wp = wp_x.shape[0]
    n_obs = obs_traj.shape[0]
    costs = np.zeros(K, dtype=np.float64)

    for k in prange(K):
        x = x0
        y = y0
        yaw = yaw0
        v = v0
        cost = 0.0
        idx_hint = start_idx
        prev_steer = u_nom[0, 0]
        prev_vcmd = u_nom[0, 1]
        prev_h_wall = 0.5
        prev_h_obs = 1.0
        has_prev_h = False

        for t in range(N):
            steer = u_nom[t, 0] + noise_eps[k, t, 0]
            if steer > max_steer:
                steer = max_steer
            elif steer < -max_steer:
                steer = -max_steer

            v_cmd = u_nom[t, 1] + noise_eps[k, t, 1]
            if v_cmd > max_speed:
                v_cmd = max_speed
            elif v_cmd < min_speed:
                v_cmd = min_speed

            # Smooth control rate penalty
            steer_prev = prev_steer
            d_steer = steer - prev_steer
            d_vcmd = v_cmd - prev_vcmd
            cost += 12.0 * (d_steer * d_steer) + 0.5 * (d_vcmd * d_vcmd)
            prev_steer = steer
            prev_vcmd = v_cmd

            # First-order steering & longitudinal lag + kinematic bicycle step
            steer_eff = steer_prev + 0.60 * (steer - steer_prev)
            dv = (v_cmd - v) * (dt / 0.18)
            max_dv = 6.0 * dt
            if dv > max_dv:
                dv = max_dv
            elif dv < -max_dv:
                dv = -max_dv
            v = v + dv
            if v < 0.0:
                v = 0.0

            x = x + v * math.cos(yaw) * dt
            y = y + v * math.sin(yaw) * dt
            yaw = _wrap_angle(yaw + (v / wheelbase) * math.tan(steer_eff) * dt)

            # Local nearest-waypoint search around idx_hint (+/- 25 points)
            best_idx = idx_hint
            best_d2 = 1e18
            for offset in range(-15, 35):
                cand = (idx_hint + offset) % n_wp
                dx = x - wp_x[cand]
                dy = y - wp_y[cand]
                d2 = dx * dx + dy * dy
                if d2 < best_d2:
                    best_d2 = d2
                    best_idx = cand
            idx_hint = best_idx

            # Signed lateral offset in waypoint frame (left = +, right = -)
            wx = wp_x[best_idx]
            wy = wp_y[best_idx]
            wpsi = wp_psi[best_idx]
            wv = wp_v[best_idx]
            d_left = wp_dl[best_idx]
            d_right = wp_dr[best_idx]
            wkappa = abs(wp_kappa[best_idx])

            dx_w = x - wx
            dy_w = y - wy
            d_lat = -dx_w * math.sin(wpsi) + dy_w * math.cos(wpsi)

            # Shield-MPPI Discrete-Time CBF for wall boundaries
            margin_left = d_left - car_radius - d_lat
            margin_right = d_right - car_radius + d_lat
            h_wall = margin_left if margin_left < margin_right else margin_right
            if h_wall < 0.0:
                cost += 12000.0 + 4000.0 * (-h_wall)
            if has_prev_h:
                # CBF condition: h_{t+1} >= (1 - alpha) * h_t  (alpha = 0.35)
                cbf_viol = 0.65 * prev_h_wall - h_wall
                if cbf_viol > 0.0:
                    cost += 2500.0 * (cbf_viol * cbf_viol)
            prev_h_wall = h_wall

            # Raceline tracking + heading alignment + curvature-gated overtaking & corner-trailing discipline
            head_err = 1.0 - math.cos(_wrap_angle(yaw - wpsi))
            obs_close_ahead = False
            for o in range(n_obs):
                dx_a = obs_traj[o, t, 0] - x
                dy_a = obs_traj[o, t, 1] - y
                fwd = dx_a * math.cos(yaw) + dy_a * math.sin(yaw)
                if 0.0 < fwd < 2.0:
                    obs_close_ahead = True
                    break

            d_lat_w = 2.5
            if wkappa >= 0.35 and obs_close_ahead:
                # Corner-trailing discipline: hold safe apex speed and pass on corner exit
                v_grip = math.sqrt(4.8 / max(wkappa, 0.05))
                v_target = min(wv, v_grip, 2.5)
                d_lat_w = 4.5
            elif wkappa < 0.22 and n_obs > 0:
                v_target = min(max_speed, wv + 0.8, 5.2)
            else:
                v_grip = math.sqrt(5.0 / max(wkappa, 0.05))
                v_target = min(wv, v_grip)
            v_err = v - v_target
            cost += d_lat_w * (d_lat * d_lat) + 18.0 * head_err + 0.8 * (v_err * v_err) - 3.0 * v * math.cos(_wrap_angle(yaw - wpsi))

            # Dynamic/static obstacle Discrete-Time CBF + collision cost (curve-propagated)
            min_h_obs = 10.0
            for o in range(n_obs):
                ox = obs_traj[o, t, 0]
                oy = obs_traj[o, t, 1]
                obs_r = obs_traj[o, t, 2]
                dist = math.hypot(x - ox, y - oy)
                safe_d = car_radius + obs_r + 0.20
                h_obs = dist - safe_d
                if h_obs < min_h_obs:
                    min_h_obs = h_obs
                if h_obs < 0.0:
                    cost += 12000.0 + 4000.0 * (-h_obs)
            if n_obs > 0:
                if has_prev_h:
                    obs_cbf_viol = 0.65 * prev_h_obs - min_h_obs
                    if obs_cbf_viol > 0.0:
                        cost += 3000.0 * (obs_cbf_viol * obs_cbf_viol)
                prev_h_obs = min_h_obs

            has_prev_h = True

        costs[k] = cost
    return costs


class MPPI_Controller:
    """Low-Pass MPPI controller for unified overtaking and raceline tracking."""

    def __init__(
        self,
        wheelbase: float = 0.33,
        max_steer: float = 0.40,
        min_speed: float = 0.0,
        max_speed: float = 6.5,
        num_samples: int = 256,
        horizon: int = 20,
        dt: float = 0.06,
        temperature: float = 15.0,
        steer_std: float = 0.14,
        speed_std: float = 0.8,
        lp_alpha: float = 0.72,
        car_radius: float = 0.24,
    ) -> None:
        self.wheelbase = float(wheelbase)
        self.max_steer = float(max_steer)
        self.min_speed = float(min_speed)
        self.max_speed = float(max_speed)
        self.K = int(num_samples)
        self.N = int(horizon)
        self.dt = float(dt)
        self.lam = float(temperature)
        self.steer_std = float(steer_std)
        self.speed_std = float(speed_std)
        self.lp_alpha = float(lp_alpha)
        self.car_radius = float(car_radius)

        self.u_nom = np.zeros((self.N, 2), dtype=np.float64)
        self.u_nom[:, 1] = 2.5
        self.rng = np.random.default_rng(42)
        self._warmed_up = False
        self._prev_xy = None

    def warmup(self) -> None:
        """Compile Numba kernels with dummy data before live control ticks."""
        if self._warmed_up:
            return
        dummy_wp = np.zeros(50, dtype=np.float64)
        dummy_dl = np.ones(50, dtype=np.float64)
        dummy_obs = np.empty((0, self.N, 3), dtype=np.float64)
        dummy_eps = np.zeros((4, self.N, 2), dtype=np.float64)
        _mppi_rollout_numba(
            0.0, 0.0, 0.0, 1.0,
            self.u_nom, dummy_eps,
            dummy_wp, dummy_wp, dummy_wp, dummy_dl, dummy_dl, dummy_dl, dummy_wp,
            0, dummy_obs,
            self.dt, self.wheelbase, self.max_steer,
            self.min_speed, self.max_speed, self.car_radius,
        )
        self._warmed_up = True

    def _sample_lp_noise(self) -> np.ndarray:
        """Sample Gaussian perturbations and apply 1st-order low-pass filter (LP-MPPI)."""
        raw = np.empty((self.K, self.N, 2), dtype=np.float64)
        raw[:, :, 0] = self.rng.normal(0.0, self.steer_std, size=(self.K, self.N))
        raw[:, :, 1] = self.rng.normal(0.0, self.speed_std, size=(self.K, self.N))

        eps = np.empty_like(raw)
        eps[:, 0, :] = raw[:, 0, :]
        a = self.lp_alpha
        b = 1.0 - a
        for t in range(1, self.N):
            eps[:, t, :] = a * eps[:, t - 1, :] + b * raw[:, t, :]
        return eps

    def main_loop(
        self,
        pose: np.ndarray,
        speed_now: float,
        global_wpnts: np.ndarray,
        obstacles: Optional[np.ndarray] = None,
        speed_scale: float = 1.0,
        speed_cap: Optional[float] = None,
    ) -> Tuple[float, float, int]:
        """Compute (speed_cmd, steer_cmd, nearest_idx) at 40 Hz."""
        if global_wpnts is None or len(global_wpnts) == 0 or pose is None:
            return 0.0, 0.0, 0

        x0 = float(pose[0, 0])
        y0 = float(pose[0, 1])
        yaw0 = float(pose[0, 2])
        v0 = max(0.0, float(speed_now) if speed_now is not None else 0.0)

        # Reset warm-start if vehicle was teleported/reset
        if self._prev_xy is not None:
            if (x0 - self._prev_xy[0]) ** 2 + (y0 - self._prev_xy[1]) ** 2 > 2.25:
                self.u_nom[:, 0] = 0.0
                self.u_nom[:, 1] = max(2.0, v0)
        self._prev_xy = (x0, y0)

        wp_x = global_wpnts[:, 0]
        wp_y = global_wpnts[:, 1]
        wp_psi = global_wpnts[:, 2]
        wp_v = global_wpnts[:, 3]
        if speed_scale != 1.0 or speed_cap is not None:
            wp_v = wp_v * float(speed_scale)
            if speed_cap is not None:
                wp_v = np.minimum(wp_v, float(speed_cap))
        wp_dl = global_wpnts[:, 4]
        wp_dr = global_wpnts[:, 5]
        wp_kappa = global_wpnts[:, 6]
        eff_max_speed = self.max_speed if speed_cap is None else min(self.max_speed, float(speed_cap))

        d2 = (wp_x - x0) ** 2 + (wp_y - y0) ** 2
        start_idx = int(np.argmin(d2))

        if obstacles is None or len(obstacles) == 0:
            obs_traj = np.empty((0, self.N, 3), dtype=np.float64)
        else:
            obs_raw = np.asarray(obstacles, dtype=np.float64)
            n_obs = obs_raw.shape[0]
            obs_traj = np.empty((n_obs, self.N, 3), dtype=np.float64)
            n_wp = len(wp_x)
            for o in range(n_obs):
                ox, oy = float(obs_raw[o, 0]), float(obs_raw[o, 1])
                ov = math.hypot(float(obs_raw[o, 2]), float(obs_raw[o, 3]))
                obs_r = float(obs_raw[o, 4])
                oidx = int(np.argmin((wp_x - ox) ** 2 + (wp_y - oy) ** 2))
                for t in range(self.N):
                    if ov > 0.1:
                        # Propagate along track tangent at nearest waypoint
                        wpsi_o = float(wp_psi[oidx])
                        ox += ov * math.cos(wpsi_o) * self.dt
                        oy += ov * math.sin(wpsi_o) * self.dt
                        # Advance oidx locally
                        best_i = oidx
                        best_d = 1e18
                        for off in range(-3, 12):
                            c = (oidx + off) % n_wp
                            dd = (wp_x[c] - ox) ** 2 + (wp_y[c] - oy) ** 2
                            if dd < best_d:
                                best_d = dd
                                best_i = c
                        oidx = best_i
                    obs_traj[o, t, 0] = ox
                    obs_traj[o, t, 1] = oy
                    obs_traj[o, t, 2] = obs_r

        eps = self._sample_lp_noise()
        costs = _mppi_rollout_numba(
            x0, y0, yaw0, v0,
            self.u_nom, eps,
            wp_x, wp_y, wp_psi, wp_v, wp_dl, wp_dr, wp_kappa,
            start_idx, obs_traj,
            self.dt, self.wheelbase, self.max_steer,
            self.min_speed, eff_max_speed, self.car_radius,
        )

        # Adaptive temperature: keep top ~25% of rollouts contributing smoothly (no winner-take-all chatter)
        min_cost = float(np.min(costs))
        q25 = float(np.percentile(costs, 25))
        eff_lam = max(self.lam, 0.5 * (q25 - min_cost))
        weights = np.exp(-(costs - min_cost) / eff_lam)
        w_sum = float(np.sum(weights))
        if w_sum > 1e-12:
            weights /= w_sum
        else:
            weights[:] = 1.0 / self.K

        du = np.tensordot(weights, eps, axes=(0, 0))
        self.u_nom += du
        self.u_nom[:, 0] = np.clip(self.u_nom[:, 0], -self.max_steer, self.max_steer)
        self.u_nom[:, 1] = np.clip(self.u_nom[:, 1], self.min_speed, eff_max_speed)

        steer_cmd = float(self.u_nom[0, 0])
        speed_cmd = float(self.u_nom[0, 1])

        # Warm-start shift for next tick
        self.u_nom[:-1] = self.u_nom[1:]
        self.u_nom[-1, 0] = 0.0
        self.u_nom[-1, 1] = float(wp_v[(start_idx + self.N) % len(wp_v)])

        return speed_cmd, steer_cmd, start_idx
