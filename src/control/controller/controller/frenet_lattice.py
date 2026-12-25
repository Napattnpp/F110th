"""Numba-Vectorized Quintic Frenet Multi-Trajectory Sampling Lattice (Contender C v5).

Paper-driven upgrades:
- FSDP / FrenetTenth (SRC-238, SRC-034): exact (1 - kappa_r * d) curvature scaling,
  kinematic steerability pruning, lateral jerk penalty, 9x3=27 speed-adaptive horizons,
  and step-integrated time t_m.
- SOfAR (SRC-228): velocity & friction-coupled elliptical obstacle barrier a_j(v_rel, mu_hat).
- Online Tire-Road Friction Observer mu_hat (Wegrzynowski et al. 2024, SRC-237).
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
def _wrap_s_diff(ds: float, track_len: float) -> float:
    half = 0.5 * track_len
    return (ds + half) % track_len - half


@njit(cache=True, fastmath=True)
def _lookup_s_idx(s_wrapped: float, wp_s: np.ndarray, hint_idx: int) -> int:
    """Fast local search for closest waypoint index to s_wrapped."""
    n = wp_s.shape[0]
    best = hint_idx % n
    best_d = abs(wp_s[best] - s_wrapped)
    for off in range(-8, 40):
        idx = (hint_idx + off) % n
        d = abs(wp_s[idx] - s_wrapped)
        if d < best_d:
            best_d = d
            best = idx
    return best


@njit(cache=True, fastmath=True)
def _plan_lattice_numba(
    s0: float,
    d0: float,
    d0_dot: float,
    v0: float,
    start_idx: int,
    last_df: float,
    wp_x: np.ndarray,
    wp_y: np.ndarray,
    wp_psi: np.ndarray,
    wp_s: np.ndarray,
    wp_v: np.ndarray,
    wp_dl: np.ndarray,
    wp_dr: np.ndarray,
    wp_kappa: np.ndarray,
    track_len: float,
    obs_frenet: np.ndarray,
    mu_hat: float,
    a_brake: float,
    a_accel: float,
    wall_margin: float,
    car_radius: float,
    max_speed: float,
    max_kappa: float,
) -> Tuple[np.ndarray, float, bool]:
    """Evaluate 9 offsets x 3 speed-adaptive horizons quintic lattice + braking fallback."""
    M = 20
    n_obs = obs_frenet.shape[0]
    a_lat_lim = max(2.0, 0.88 * mu_hat * 9.81)
    a_min_stop = max(2.2, 0.78 * mu_hat * 9.81)

    # Speed-adaptive horizons (FSDP / FrenetTenth)
    h0 = max(1.3, 0.45 * v0)
    h1 = max(2.5, 0.80 * v0)
    h2 = max(4.2, 1.25 * v0)
    horizons = np.array([h0, h1, h2], dtype=np.float64)
    fracs = np.array([-0.95, -0.75, -0.50, -0.25, 0.0, 0.25, 0.50, 0.75, 0.95], dtype=np.float64)

    best_cost = 1e18
    best_df = 0.0
    found = False
    best_traj = np.zeros((M, 8), dtype=np.float64)
    cand_traj = np.zeros((M, 8), dtype=np.float64)

    c1 = d0_dot
    if c1 > 0.45:
        c1 = 0.45
    elif c1 < -0.45:
        c1 = -0.45

    for h_i in range(3):
        L = horizons[h_i]
        ds_step = L / float(M - 1)
        s_end = (s0 + L) % track_len
        end_idx = _lookup_s_idx(s_end, wp_s, start_idx)
        dl_end = max(0.0, wp_dl[end_idx] - wall_margin)
        dr_end = max(0.0, wp_dr[end_idx] - wall_margin)

        for f_i in range(9):
            frac = fracs[f_i]
            if frac > 0.0:
                d_f = frac * dl_end
            elif frac < 0.0:
                d_f = frac * dr_end
            else:
                d_f = 0.0

            # Exact quintic lateral polynomial d(u) with d''(0)=0, d'(L)=0, d''(L)=0
            D = d_f - d0 - c1 * L
            A = 10.0 * D + 4.0 * c1 * L
            B = -15.0 * D - 7.0 * c1 * L
            C = 6.0 * D + 3.0 * c1 * L

            ok = True
            min_wall_clr = 10.0
            min_obs_clr = 10.0
            sum_d2 = 0.0
            sum_dd2 = 0.0
            sum_ddd2 = 0.0
            hint = start_idx
            t_m = 0.0
            v_prev_step = max(v0, 1.2)

            for m in range(M):
                tau = float(m) / float(M - 1)
                u = tau * L
                tau2 = tau * tau
                tau3 = tau2 * tau
                tau4 = tau3 * tau
                tau5 = tau4 * tau

                d_m = d0 + c1 * L * tau + A * tau3 + B * tau4 + C * tau5
                d_prime = c1 + (3.0 * A * tau2 + 4.0 * B * tau3 + 5.0 * C * tau4) / L
                d_ddot = (6.0 * A * tau + 12.0 * B * tau2 + 20.0 * C * tau3) / (L * L)
                d_ddd = (6.0 * A + 24.0 * B * tau + 60.0 * C * tau2) / (L * L * L)

                s_m = (s0 + u) % track_len
                idx = _lookup_s_idx(s_m, wp_s, hint)
                hint = idx

                dl_m = wp_dl[idx]
                dr_m = wp_dr[idx]
                clr_l = dl_m - d_m
                clr_r = dr_m + d_m
                w_clr = clr_l if clr_l < clr_r else clr_r
                if w_clr < wall_margin:
                    ok = False
                    break
                if w_clr < min_wall_clr:
                    min_wall_clr = w_clr

                # Exact Frenet curvature with (1 - kappa_r * d) scaling (FSDP Eq. 11 / FrenetTenth)
                kr = wp_kappa[idx]
                one_minus_kd = 1.0 - kr * d_m
                if one_minus_kd < 0.25:
                    one_minus_kd = 0.25
                d_prime_s = d_prime / one_minus_kd
                kappa_true = (kr + d_ddot / (one_minus_kd * one_minus_kd)) / (
                    one_minus_kd * ((1.0 + d_prime_s * d_prime_s) ** 1.5)
                )
                abs_k = abs(kappa_true)
                if abs_k > max_kappa * 1.05:
                    ok = False
                    break

                # Friction-coupled cornering speed + modest straight passing boost
                v_lat = math.sqrt(a_lat_lim / max(abs_k, 0.05))
                v_m = wp_v[idx]
                if n_obs > 0 and abs(d_f) > 0.15 and abs_k < 0.22:
                    v_m = v_m * 1.12
                if v_lat < v_m:
                    v_m = v_lat
                if max_speed < v_m:
                    v_m = max_speed

                # Step-integrated trajectory time (FSDP Eq. 7)
                if m > 0:
                    t_m += ds_step / max(v_prev_step, 0.6)

                # SOfAR velocity-aware elliptical obstacle barrier (SRC-228 Eq. 3)
                for o in range(n_obs):
                    os0 = obs_frenet[o, 0]
                    od0 = obs_frenet[o, 1]
                    ovs = obs_frenet[o, 2]
                    orad = obs_frenet[o, 3]
                    o_static = obs_frenet[o, 4] > 0.5
                    os_t = os0 if o_static else ((os0 + ovs * t_m) % track_len)
                    ds_o = abs(_wrap_s_diff(s_m - os_t, track_len))

                    v_rel = v_prev_step - (0.0 if o_static else ovs)
                    if v_rel < 0.0:
                        v_rel = 0.0
                    # Velocity-coupled longitudinal semi-axis (capped so close-range maneuvers stay feasible)
                    a_j = (orad + 0.24) + min(0.75, 0.35 * (v_rel * v_rel) / (2.0 * a_min_stop))
                    b_j = car_radius + orad + (0.11 if o_static else 0.09)
                    if ds_o < a_j:
                        dd_o = abs(d_m - od0)
                        h_obs = (ds_o / a_j) ** 2 + (dd_o / b_j) ** 2 - 1.0
                        if h_obs < 0.0:
                            ok = False
                            break
                        lat_gap = dd_o - (car_radius + orad)
                        if lat_gap < min_obs_clr:
                            min_obs_clr = lat_gap
                if not ok:
                    break

                wpsi = wp_psi[idx]
                x_m = wp_x[idx] - d_m * math.sin(wpsi)
                y_m = wp_y[idx] + d_m * math.cos(wpsi)
                psi_m = _wrap_angle(wpsi + math.atan(d_prime_s))
                tb_sum = dl_m + dr_m
                norm_tb = (w_clr / tb_sum) if tb_sum > 1e-4 else 0.5

                cand_traj[m, 0] = x_m
                cand_traj[m, 1] = y_m
                cand_traj[m, 2] = v_m
                cand_traj[m, 3] = norm_tb
                cand_traj[m, 4] = s_m
                cand_traj[m, 5] = kappa_true
                cand_traj[m, 6] = psi_m
                cand_traj[m, 7] = 0.0

                v_prev_step = v_m
                sum_d2 += d_m * d_m
                sum_dd2 += d_ddot * d_ddot
                sum_ddd2 += d_ddd * d_ddd

            if not ok:
                continue

            # Backward Euler braking + forward accel pass (friction-coupled a_brake, a_accel)
            for m in range(M - 2, -1, -1):
                v_next = cand_traj[m + 1, 2]
                v_brk = math.sqrt(v_next * v_next + 2.0 * a_brake * ds_step)
                if v_brk < cand_traj[m, 2]:
                    cand_traj[m, 2] = v_brk
            for m in range(1, M):
                v_prev = cand_traj[m - 1, 2]
                v_acc = math.sqrt(v_prev * v_prev + 2.0 * a_accel * ds_step)
                if v_acc < cand_traj[m, 2]:
                    cand_traj[m, 2] = v_acc

            mean_v = 0.0
            for m in range(M):
                mean_v += cand_traj[m, 2]
            mean_v /= float(M)

            min_clr = min_wall_clr if min_wall_clr < min_obs_clr else min_obs_clr
            obs_clr_pen = (0.75 / max(min_obs_clr - 0.10 + 0.08, 0.06)) if min_obs_clr < 5.0 else 0.0
            commit_bonus = -0.25 if (n_obs > 0 and abs(d_f) > 0.15) else 0.0
            cost = (
                -2.2 * mean_v
                + 1.4 * (d_f * d_f)
                + 0.45 * (sum_d2 / float(M))
                + 0.25 * (sum_dd2 / float(M))
                + 0.015 * (sum_ddd2 / float(M))
                + 0.40 / max(min_clr - wall_margin + 0.08, 0.06)
                + obs_clr_pen
                + 0.85 * abs(d_f - last_df)
                + commit_bonus
                - 0.12 * L
            )

            if cost < best_cost:
                best_cost = cost
                best_df = d_f
                found = True
                for m in range(M):
                    for j in range(8):
                        best_traj[m, j] = cand_traj[m, j]

    if found:
        return best_traj, best_df, True

    # Fallback: in-lane braking trajectory smoothly decelerating to 0.0 m/s before nearest obstacle
    L_fb = 4.0
    ds_fb = L_fb / float(M - 1)
    nearest_obs_ds = L_fb
    for o in range(n_obs):
        ds_ahead = (obs_frenet[o, 0] - s0) % track_len
        if 0.0 < ds_ahead < nearest_obs_ds:
            nearest_obs_ds = ds_ahead
    stop_dist = max(0.0, nearest_obs_ds - 0.85)

    hint = start_idx
    for m in range(M):
        u = float(m) * ds_fb
        s_m = (s0 + u) % track_len
        idx = _lookup_s_idx(s_m, wp_s, hint)
        hint = idx
        wpsi = wp_psi[idx]
        d_m = d0 * max(0.0, 1.0 - u / L_fb)
        rem = stop_dist - u
        v_m = math.sqrt(2.0 * a_brake * rem) if rem > 0.05 else 0.0
        if v_m > wp_v[idx]:
            v_m = wp_v[idx]
        if v_m > max_speed:
            v_m = max_speed
        best_traj[m, 0] = wp_x[idx] - d_m * math.sin(wpsi)
        best_traj[m, 1] = wp_y[idx] + d_m * math.cos(wpsi)
        best_traj[m, 2] = v_m
        best_traj[m, 3] = 0.5
        best_traj[m, 4] = s_m
        best_traj[m, 5] = wp_kappa[idx]
        best_traj[m, 6] = wpsi
        best_traj[m, 7] = -a_brake

    return best_traj, 0.0, False


class FrenetLatticePlanner:
    """Delay-compensated Numba Frenet Multi-Trajectory Lattice Planner (Contender C v5)."""

    def __init__(
        self,
        wheelbase: float = 0.33,
        max_steer: float = 0.40,
        max_steer_rate: float = 2.8,
        mu_eff: float = 0.72,
        t_delay: float = 0.045,
        ctrl_dt: float = 0.025,
        wall_margin: float = 0.20,
        car_radius: float = 0.16,
        max_speed: float = 7.2,
    ) -> None:
        self.wheelbase = float(wheelbase)
        self.max_steer = float(max_steer)
        self.max_kappa = math.tan(self.max_steer) / max(self.wheelbase, 0.1)
        self.max_steer_rate = float(max_steer_rate)
        self.mu_eff = float(mu_eff)
        self.mu_hat = float(np.clip(mu_eff, 0.45, 0.98))
        self.t_delay = max(0.0, float(t_delay))
        self.ctrl_dt = max(0.005, float(ctrl_dt))
        self.wall_margin = float(wall_margin)
        self.car_radius = float(car_radius)
        self.max_speed = float(max_speed)

        self._last_df = 0.0
        self._warmed_up = False
        self._prev_xy = None
        self._last_eff_steer = 0.0
        self._cmd_hist = deque(maxlen=max(2, int(math.ceil(self.t_delay / self.ctrl_dt)) + 2))
        self._cached_wp_ref = None
        self._cached_wp_cols = None

    def warmup(self) -> None:
        """JIT-compile the Numba lattice kernel before live ticks."""
        if self._warmed_up:
            return
        n = 50
        s_arr = np.linspace(0.0, 5.0, n, dtype=np.float64)
        z = np.zeros(n, dtype=np.float64)
        o = np.ones(n, dtype=np.float64)
        obs = np.empty((0, 5), dtype=np.float64)
        _plan_lattice_numba(
            0.0, 0.0, 0.0, 2.0, 0, 0.0,
            s_arr, z, z, s_arr, o * 3.0, o, o, z, 5.1,
            obs, self.mu_hat, 3.8, 3.5, self.wall_margin, self.car_radius,
            self.max_speed, self.max_kappa,
        )
        self._warmed_up = True

    def update_friction_estimate(self, v_now: float, omega_meas: float) -> float:
        """Online tire-road friction mu_hat observer (Wegrzynowski et al. 2024, SRC-237)."""
        v_f = float(v_now or 0.0)
        om_f = float(omega_meas or 0.0)
        steer_delayed = self._cmd_hist[0][0] if self._cmd_hist else self._last_eff_steer
        if v_f > 1.5 and abs(steer_delayed) > 0.07:
            omega_kin = (v_f / self.wheelbase) * math.tan(steer_delayed)
            if abs(omega_kin) > 0.35 and (om_f * omega_kin) > 0.0:
                r_grip = min(1.15, max(0.35, abs(om_f) / abs(omega_kin)))
                ay_meas = abs(v_f * om_f)
                if r_grip < 0.88 and ay_meas > 1.5:
                    # Understeer/tire saturation: drop mu_hat fast (asymmetric safety)
                    mu_obs = min(0.95, max(0.45, (ay_meas / 9.81) / 0.92))
                    self.mu_hat = 0.82 * self.mu_hat + 0.18 * mu_obs
                elif r_grip >= 0.94 and ay_meas > (self.mu_hat * 9.81 * 0.72):
                    # Clean high-g cornering with zero understeer: slowly raise mu_hat
                    mu_obs = min(0.95, (ay_meas / 9.81) / 0.82)
                    self.mu_hat = 0.98 * self.mu_hat + 0.02 * mu_obs
        self.mu_hat = float(np.clip(self.mu_hat, 0.45, 0.98))
        return self.mu_hat

    def record_command(self, steer_cmd: float, speed_cmd: float) -> None:
        """Record latest control command into the delay compensation FIFO."""
        self._cmd_hist.append((float(steer_cmd), float(speed_cmd)))
        max_ds = self.max_steer_rate * self.ctrl_dt
        ds = float(steer_cmd) - self._last_eff_steer
        self._last_eff_steer += max(-max_ds, min(max_ds, ds))

    def predict_delayed_pose(self, pose: np.ndarray, speed_now: float) -> Tuple[np.ndarray, float]:
        """Smith-style forward-state prediction over t_delay."""
        x = float(pose[0, 0])
        y = float(pose[0, 1])
        yaw = float(pose[0, 2])
        v = max(0.0, float(speed_now or 0.0))

        if self._prev_xy is not None:
            if (x - self._prev_xy[0]) ** 2 + (y - self._prev_xy[1]) ** 2 > 2.25:
                self._cmd_hist.clear()
                self._last_eff_steer = 0.0
                self._last_df = 0.0
        self._prev_xy = (x, y)

        if self.t_delay <= 1e-4 or not self._cmd_hist:
            return np.array([[x, y, yaw]], dtype=np.float64), v

        steer_eff = self._last_eff_steer
        rem = self.t_delay
        cmds = list(self._cmd_hist)
        n_needed = min(len(cmds), max(1, int(math.ceil(self.t_delay / self.ctrl_dt))))
        for cmd_steer, cmd_speed in cmds[-n_needed:]:
            step_dt = min(self.ctrl_dt, rem)
            if step_dt <= 1e-6:
                break
            max_ds = self.max_steer_rate * step_dt
            ds = cmd_steer - steer_eff
            steer_eff += max(-max_ds, min(max_ds, ds))
            dv = max(-6.0 * step_dt, min(6.0 * step_dt, (cmd_speed - v) * (step_dt / 0.18)))
            v = max(0.0, v + dv)
            x += v * math.cos(yaw) * step_dt
            y += v * math.sin(yaw) * step_dt
            yaw = (yaw + (v / self.wheelbase) * math.tan(steer_eff) * step_dt + math.pi) % (2.0 * math.pi) - math.pi
            rem -= step_dt

        return np.array([[x, y, yaw]], dtype=np.float64), v

    def plan(
        self,
        pose: np.ndarray,
        speed_now: float,
        global_wpnts: np.ndarray,
        track_length: float,
        obstacles_frenet: Optional[np.ndarray] = None,
        speed_scale: float = 1.0,
        speed_cap: Optional[float] = None,
    ) -> Tuple[np.ndarray, np.ndarray, float, bool]:
        """Return (winning_wpnts_in_map, delayed_pose, delayed_speed, feasible)."""
        delayed_pose, delayed_v = self.predict_delayed_pose(pose, speed_now)
        if global_wpnts is None or len(global_wpnts) == 0:
            return np.zeros((0, 8), dtype=np.float64), delayed_pose, delayed_v, False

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
                np.ascontiguousarray(global_wpnts[:, 7], dtype=np.float64),
            )
        wp_x, wp_y, wp_psi, wp_v_base, wp_dl, wp_dr, wp_kappa, wp_s = self._cached_wp_cols
        if speed_scale != 1.0 or speed_cap is not None:
            wp_v = np.ascontiguousarray(wp_v_base * float(speed_scale), dtype=np.float64)
            if speed_cap is not None:
                wp_v = np.minimum(wp_v, float(speed_cap))
        else:
            wp_v = wp_v_base

        xp, yp, yawp = float(delayed_pose[0, 0]), float(delayed_pose[0, 1]), float(delayed_pose[0, 2])
        d2 = (wp_x - xp) ** 2 + (wp_y - yp) ** 2
        start_idx = int(np.argmin(d2))

        wx, wy, wpsi = float(wp_x[start_idx]), float(wp_y[start_idx]), float(wp_psi[start_idx])
        dx, dy = xp - wx, yp - wy
        s0 = (float(wp_s[start_idx]) + dx * math.cos(wpsi) + dy * math.sin(wpsi)) % float(track_length)
        d0 = -dx * math.sin(wpsi) + dy * math.cos(wpsi)
        yaw_err = (yawp - wpsi + math.pi) % (2.0 * math.pi) - math.pi
        d0_dot = math.tan(max(-0.55, min(0.55, yaw_err)))

        if obstacles_frenet is None or len(obstacles_frenet) == 0:
            obs_arr = np.empty((0, 5), dtype=np.float64)
        else:
            obs_arr = np.ascontiguousarray(obstacles_frenet, dtype=np.float64)
            if self.t_delay > 1e-4:
                obs_arr = obs_arr.copy()
                dyn_mask = obs_arr[:, 4] < 0.5
                obs_arr[dyn_mask, 0] = (obs_arr[dyn_mask, 0] + obs_arr[dyn_mask, 2] * self.t_delay) % float(track_length)

        a_brake = min(4.2, 0.78 * self.mu_hat * 9.81)
        a_accel = min(4.0, 0.72 * self.mu_hat * 9.81)
        eff_max_v = self.max_speed if speed_cap is None else min(self.max_speed, float(speed_cap))
        traj, chosen_df, feasible = _plan_lattice_numba(
            s0, d0, d0_dot, delayed_v, start_idx, self._last_df,
            wp_x, wp_y, wp_psi, wp_s, wp_v, wp_dl, wp_dr, wp_kappa,
            float(track_length), obs_arr,
            self.mu_hat, a_brake, a_accel, self.wall_margin, self.car_radius,
            eff_max_v, self.max_kappa,
        )
        self._last_df = float(chosen_df)
        return traj, delayed_pose, delayed_v, bool(feasible)
