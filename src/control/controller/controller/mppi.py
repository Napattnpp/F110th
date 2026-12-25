"""LP-MPPI (Low-Pass Model Predictive Path Integral) controller for F1TENTH racing.

Contender B (Sim2Real Upgraded Shield-LP-MPPI):
- Smith-style forward-state delay compensation over t_delay command FIFO (SRC-216, SRC-235).
- Hardware-faithful kinematic bicycle rollout with servo slew limit and combined
  friction-circle penalty parameterized by mu_eff (arXiv:2408.15610).
- SOfAR context-adaptive discrete-time wall CBF decay alpha_wall(v, kappa) (SRC-228).
- ATOM-CBF velocity/uncertainty-aware obstacle safety margin (SRC-224).
"""

from collections import deque
import math
from typing import Optional, Tuple

from numba import njit
import numpy as np


@njit(cache=True, fastmath=True)
def _wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


@njit(cache=True, fastmath=True)
def _mppi_rollout_numba(
    x0: float,
    y0: float,
    yaw0: float,
    v0: float,
    steer0: float,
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
    max_steer_rate: float,
    min_speed: float,
    max_speed: float,
    car_radius: float,
    mu_eff: float,
) -> np.ndarray:
    """Evaluate K noisy control rollouts in parallel and return total costs."""
    K = noise_eps.shape[0]
    N = noise_eps.shape[1]
    n_wp = wp_x.shape[0]
    n_obs = obs_traj.shape[0]
    costs = np.zeros(K, dtype=np.float64)

    a_lat_lim = max(2.0, mu_eff * 9.81)
    a_x_lim = min(6.0, a_lat_lim * 0.95)
    max_dsteer = max_steer_rate * dt

    for k in range(K):
        x = x0
        y = y0
        yaw = yaw0
        v = v0
        cost = 0.0
        idx_hint = start_idx
        prev_steer = steer0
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
            d_steer = steer - prev_steer
            d_vcmd = v_cmd - prev_vcmd
            cost += 10.0 * (d_steer * d_steer) + 0.4 * (d_vcmd * d_vcmd)

            # Hardware-faithful servo slew-rate limit + longitudinal lag
            if d_steer > max_dsteer:
                steer_eff = prev_steer + max_dsteer
            elif d_steer < -max_dsteer:
                steer_eff = prev_steer - max_dsteer
            else:
                steer_eff = steer
            prev_steer = steer_eff
            prev_vcmd = v_cmd

            dv = (v_cmd - v) * (dt / 0.18)
            max_dv = 6.0 * dt
            if dv > max_dv:
                dv = max_dv
            elif dv < -max_dv:
                dv = -max_dv
            v = v + dv
            if v < 0.0:
                v = 0.0

            # Combined friction-circle penalty (prevents understeer wall-outs on low-mu floors)
            a_x = dv / dt
            a_lat = (v * v) * abs(math.tan(steer_eff)) / wheelbase
            fc_ratio_sq = (a_x / a_x_lim) ** 2 + (a_lat / a_lat_lim) ** 2
            if fc_ratio_sq > 1.0:
                fc_excess = fc_ratio_sq - 1.0
                cost += 1800.0 * (fc_excess * fc_excess) + 400.0 * fc_excess

            x = x + v * math.cos(yaw) * dt
            y = y + v * math.sin(yaw) * dt
            yaw = _wrap_angle(yaw + (v / wheelbase) * math.tan(steer_eff) * dt)

            # Local nearest-waypoint search around idx_hint (max step ~3.5 wpnts)
            best_idx = idx_hint
            best_d2 = 1e18
            for offset in range(-6, 18):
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

            # SOfAR Context-Adaptive Discrete-Time Wall CBF (SRC-228)
            margin_left = d_left - car_radius - d_lat
            margin_right = d_right - car_radius + d_lat
            h_wall = margin_left if margin_left < margin_right else margin_right
            if h_wall < 0.0:
                cost += 12000.0 + 4000.0 * (-h_wall)
            if has_prev_h:
                alpha_wall = 0.45 - 0.04 * v - 0.25 * wkappa
                if alpha_wall < 0.18:
                    alpha_wall = 0.18
                elif alpha_wall > 0.45:
                    alpha_wall = 0.45
                cbf_viol = (1.0 - alpha_wall) * prev_h_wall - h_wall
                if cbf_viol > 0.0:
                    cost += 2500.0 * (cbf_viol * cbf_viol)
            prev_h_wall = h_wall

            # Check obstacle proximity ahead
            obs_close_ahead = False
            obs_within_45 = False
            cos_yaw = math.cos(yaw)
            sin_yaw = math.sin(yaw)
            for o in range(n_obs):
                dx_a = obs_traj[o, t, 0] - x
                dy_a = obs_traj[o, t, 1] - y
                dist_a = math.hypot(dx_a, dy_a)
                if dist_a < 4.5:
                    obs_within_45 = True
                fwd = dx_a * cos_yaw + dy_a * sin_yaw
                if 0.0 < fwd < 2.2:
                    obs_close_ahead = True

            # Raceline tracking + friction-aware velocity target + open-track pace unlock
            head_cos = math.cos(_wrap_angle(yaw - wpsi))
            head_err = 1.0 - head_cos
            v_grip = math.sqrt((a_lat_lim * 0.88) / max(wkappa, 0.05))

            d_lat_w = 2.4
            v_err_w = 1.0
            prog_w = 3.2
            if wkappa >= 0.35 and obs_close_ahead:
                v_target = min(wv, v_grip, 2.4)
                d_lat_w = 2.0
            elif wkappa < 0.22 and obs_within_45:
                v_target = min(max_speed, wv + 0.6, v_grip, 5.2)
            elif (not obs_within_45) and h_wall > 0.22:
                # Open-track pace unlock bounded by mu_eff grip
                v_target = min(max_speed, wv, v_grip)
                v_err_w = 1.6
                prog_w = 4.2
            else:
                v_target = min(max_speed, wv, v_grip)

            v_err = v - v_target
            cost += (
                d_lat_w * (d_lat * d_lat)
                + 18.0 * head_err
                + v_err_w * (v_err * v_err)
                - prog_w * v * head_cos
            )

            # ATOM-CBF Obstacle Collision & Velocity/Uncertainty-Aware Margin (SRC-224)
            min_h_obs = 10.0
            vx_ego = v * cos_yaw
            vy_ego = v * sin_yaw
            for o in range(n_obs):
                ox = obs_traj[o, t, 0]
                oy = obs_traj[o, t, 1]
                obs_r = obs_traj[o, t, 2]
                ovx = obs_traj[o, t, 3]
                ovy = obs_traj[o, t, 4]
                dx_o = ox - x
                dy_o = oy - y
                dist = math.hypot(dx_o, dy_o)
                inv_d = 1.0 / (dist if dist > 1e-4 else 1e-4)
                v_closing = (vx_ego - ovx) * (dx_o * inv_d) + (vy_ego - ovy) * (dy_o * inv_d)
                if v_closing < 0.0:
                    v_closing = 0.0

                # Hard collision boundary (keeps >=0.52m clearance on 1.5m tracks without hairpin deadlock)
                safe_d_hard = car_radius + obs_r + 0.08
                h_obs = dist - safe_d_hard
                if h_obs < min_h_obs:
                    min_h_obs = h_obs
                if h_obs < 0.0:
                    cost += 12000.0 + 4000.0 * (-h_obs)

                # Soft velocity + odom-uncertainty cushion (pushes wide margin on open straights)
                safe_d_soft = safe_d_hard + 0.14 + 0.08 * v_closing
                if dist < safe_d_soft:
                    soft_viol = safe_d_soft - dist
                    cost += 650.0 * (soft_viol * soft_viol)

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
    """Delay-Compensated Adaptive-CBF LP-MPPI controller (Contender B)."""

    def __init__(
        self,
        wheelbase: float = 0.33,
        max_steer: float = 0.40,
        max_steer_rate: float = 2.8,
        min_speed: float = 0.0,
        max_speed: float = 6.5,
        num_samples: int = 256,
        horizon: int = 22,
        dt: float = 0.05,
        temperature: float = 15.0,
        steer_std: float = 0.14,
        speed_std: float = 0.8,
        lp_alpha: float = 0.72,
        car_radius: float = 0.24,
        mu_eff: float = 0.72,
        t_delay: float = 0.045,
        ctrl_dt: float = 0.025,
    ) -> None:
        self.wheelbase = float(wheelbase)
        self.max_steer = float(max_steer)
        self.max_steer_rate = float(max_steer_rate)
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
        self.mu_eff = float(mu_eff)
        self.t_delay = max(0.0, float(t_delay))
        self.ctrl_dt = max(0.005, float(ctrl_dt))

        self.u_nom = np.zeros((self.N, 2), dtype=np.float64)
        self.u_nom[:, 1] = 2.5
        self.rng = np.random.default_rng(42)
        self._warmed_up = False
        self._prev_xy = None
        self._last_eff_steer = 0.0
        self._cmd_hist = deque(maxlen=max(2, int(math.ceil(self.t_delay / self.ctrl_dt)) + 2))
        self._cached_wp_ref = None
        self._cached_wp_cols = None

    def warmup(self) -> None:
        """Compile Numba kernels with dummy data before live control ticks."""
        if self._warmed_up:
            return
        dummy_wp = np.zeros(50, dtype=np.float64)
        dummy_dl = np.ones(50, dtype=np.float64)
        dummy_obs = np.empty((0, self.N, 5), dtype=np.float64)
        dummy_eps = np.zeros((4, self.N, 2), dtype=np.float64)
        _mppi_rollout_numba(
            0.0, 0.0, 0.0, 1.0, 0.0,
            self.u_nom, dummy_eps,
            dummy_wp, dummy_wp, dummy_wp, dummy_dl, dummy_dl, dummy_dl, dummy_wp,
            0, dummy_obs,
            self.dt, self.wheelbase, self.max_steer, self.max_steer_rate,
            self.min_speed, self.max_speed, self.car_radius, self.mu_eff,
        )
        self._warmed_up = True

    def _predict_delayed_state(
        self, x0: float, y0: float, yaw0: float, v0: float
    ) -> Tuple[float, float, float, float, float]:
        """Smith-style forward-state prediction over t_delay using buffered commands."""
        x, y, yaw, v = x0, y0, yaw0, v0
        steer_eff = self._last_eff_steer
        if self.t_delay <= 1e-4 or not self._cmd_hist:
            return x, y, yaw, v, steer_eff

        rem = self.t_delay
        # Replay oldest-to-newest commands covering the actuator/pipeline delay window
        cmds = list(self._cmd_hist)
        n_needed = min(len(cmds), max(1, int(math.ceil(self.t_delay / self.ctrl_dt))))
        for cmd_steer, cmd_speed in cmds[-n_needed:]:
            step_dt = min(self.ctrl_dt, rem)
            if step_dt <= 1e-6:
                break
            max_ds = self.max_steer_rate * step_dt
            ds = cmd_steer - steer_eff
            if ds > max_ds:
                steer_eff += max_ds
            elif ds < -max_ds:
                steer_eff -= max_ds
            else:
                steer_eff = cmd_steer

            dv = (cmd_speed - v) * (step_dt / 0.18)
            max_dv = 6.0 * step_dt
            dv = max(-max_dv, min(max_dv, dv))
            v = max(0.0, v + dv)
            x += v * math.cos(yaw) * step_dt
            y += v * math.sin(yaw) * step_dt
            yaw = (yaw + (v / self.wheelbase) * math.tan(steer_eff) * step_dt + math.pi) % (2.0 * math.pi) - math.pi
            rem -= step_dt
        return x, y, yaw, v, steer_eff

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

        # Reset warm-start & delay buffer if vehicle was teleported/reset
        if self._prev_xy is not None:
            if (x0 - self._prev_xy[0]) ** 2 + (y0 - self._prev_xy[1]) ** 2 > 2.25:
                self.u_nom[:, 0] = 0.0
                self.u_nom[:, 1] = max(2.0, v0)
                self._cmd_hist.clear()
                self._last_eff_steer = 0.0
        self._prev_xy = (x0, y0)

        # Delay-compensated initial state for rollout
        xp, yp, yawp, vp, steer_p = self._predict_delayed_state(x0, y0, yaw0, v0)

        if self._cached_wp_ref is not global_wpnts:
            self._cached_wp_ref = global_wpnts
            self._cached_wp_cols = (
                np.ascontiguousarray(global_wpnts[:, 0], dtype=np.float64),
                np.ascontiguousarray(global_wpnts[:, 1], dtype=np.float64),
                np.ascontiguousarray(global_wpnts[:, 2], dtype=np.float64),
                np.ascontiguousarray(global_wpnts[:, 3], dtype=np.float64),
                np.ascontiguousarray(global_wpnts[:, 4], dtype=np.float64),
                np.ascontiguousarray(global_wpnts[:, 5], dtype=np.float64),
                np.ascontiguousarray(global_wpnts[:, 6], dtype=np.float64),
            )
        wp_x, wp_y, wp_psi, wp_v_base, wp_dl, wp_dr, wp_kappa = self._cached_wp_cols
        if speed_scale != 1.0 or speed_cap is not None:
            wp_v = np.ascontiguousarray(wp_v_base * float(speed_scale), dtype=np.float64)
            if speed_cap is not None:
                wp_v = np.minimum(wp_v, float(speed_cap))
        else:
            wp_v = wp_v_base
        eff_max_speed = self.max_speed if speed_cap is None else min(self.max_speed, float(speed_cap))

        d2 = (wp_x - xp) ** 2 + (wp_y - yp) ** 2
        start_idx = int(np.argmin(d2))

        if obstacles is None or len(obstacles) == 0:
            obs_traj = np.empty((0, self.N, 5), dtype=np.float64)
        else:
            obs_raw = np.asarray(obstacles, dtype=np.float64)
            n_obs = obs_raw.shape[0]
            obs_traj = np.empty((n_obs, self.N, 5), dtype=np.float64)
            n_wp = len(wp_x)
            for o in range(n_obs):
                ox, oy = float(obs_raw[o, 0]), float(obs_raw[o, 1])
                ov = math.hypot(float(obs_raw[o, 2]), float(obs_raw[o, 3]))
                obs_r = float(obs_raw[o, 4])
                oidx = int(np.argmin((wp_x - ox) ** 2 + (wp_y - oy) ** 2))
                # Advance obstacle by t_delay to stay time-aligned with delayed ego state
                if ov > 0.1 and self.t_delay > 1e-4:
                    wpsi_o = float(wp_psi[oidx])
                    ox += ov * math.cos(wpsi_o) * self.t_delay
                    oy += ov * math.sin(wpsi_o) * self.t_delay
                for t in range(self.N):
                    wpsi_o = float(wp_psi[oidx])
                    ovx = ov * math.cos(wpsi_o) if ov > 0.1 else 0.0
                    ovy = ov * math.sin(wpsi_o) if ov > 0.1 else 0.0
                    if ov > 0.1:
                        ox += ovx * self.dt
                        oy += ovy * self.dt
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
                    obs_traj[o, t, 3] = ovx
                    obs_traj[o, t, 4] = ovy

        eps = self._sample_lp_noise()
        costs = _mppi_rollout_numba(
            xp, yp, yawp, vp, steer_p,
            self.u_nom, eps,
            wp_x, wp_y, wp_psi, wp_v, wp_dl, wp_dr, wp_kappa,
            start_idx, obs_traj,
            self.dt, self.wheelbase, self.max_steer, self.max_steer_rate,
            self.min_speed, eff_max_speed, self.car_radius, self.mu_eff,
        )

        # Adaptive temperature: keep top ~25% of rollouts contributing smoothly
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

        # Record command in delay FIFO & advance estimated effective steering
        self._cmd_hist.append((steer_cmd, speed_cmd))
        max_ds_ctrl = self.max_steer_rate * self.ctrl_dt
        ds_ctrl = steer_cmd - self._last_eff_steer
        self._last_eff_steer += max(-max_ds_ctrl, min(max_ds_ctrl, ds_ctrl))

        # Warm-start shift for next tick
        self.u_nom[:-1] = self.u_nom[1:]
        self.u_nom[-1, 0] = 0.0
        self.u_nom[-1, 1] = float(wp_v[(start_idx + self.N) % len(wp_v)])

        return speed_cmd, steer_cmd, start_idx
