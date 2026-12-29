"""1:1 Python/NumPy port of the 6-DoF interceptor + OGL_SINGER_FOV environment.

Coordinate frame (matches Three.js replay/sim.js):
  +X right, +Y up (thrust axis in body frame), -Z forward.
All 3D vectors inside the 18-dim RL observation are rotated into the Body Frame.
"""

from __future__ import annotations

import json
import math
import sys
from collections import deque
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np

G = 9.81
SIM_DT = 1.0 / 120.0
RL_DECIMATION = 4  # 30 Hz policy rate (120 / 4)
INTERCEPT_RADIUS = 2.0
NOSE_OFFSET = 3.02
MAX_VISION_RANGE = 35.0
FOV_HALF_RAD = math.radians(80.0)
NAV_N = 4.2
SINGER_TAU_M = 0.32
MAX_ACCEL_DEFAULT = 14.0 * G
RESIDUAL_MAX_G = 3.5
RESIDUAL_MAX_ACCEL = RESIDUAL_MAX_G * G


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def _smoothstep(x: float, e0: float = 0.0, e1: float = 1.0) -> float:
    t = _clamp((x - e0) / max(e1 - e0, 1e-9), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def _clamp_vec(v: np.ndarray, max_len: float) -> np.ndarray:
    n = float(np.linalg.norm(v))
    if n > max_len and n > 1e-6:
        return v * (max_len / n)
    return v


def _quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    # Quaternion format: [x, y, z, w] (same as Three.js)
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ], dtype=np.float64)


def _quat_norm(q: np.ndarray) -> np.ndarray:
    n = float(np.linalg.norm(q))
    return q / n if n > 1e-12 else np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)


def _quat_conj(q: np.ndarray) -> np.ndarray:
    return np.array([-q[0], -q[1], -q[2], q[3]], dtype=np.float64)


def _quat_rotate(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    u = q[:3]
    s = q[3]
    return 2.0 * float(np.dot(u, v)) * u + (s * s - float(np.dot(u, u))) * v + 2.0 * s * np.cross(u, v)


def _quat_from_axis_angle(axis: np.ndarray, angle: float) -> np.ndarray:
    half = 0.5 * angle
    s = math.sin(half)
    return _quat_norm(np.array([axis[0] * s, axis[1] * s, axis[2] * s, math.cos(half)], dtype=np.float64))


def _quat_angle(a: np.ndarray, b: np.ndarray) -> float:
    dot = abs(_clamp(float(np.dot(a, b)), -1.0, 1.0))
    return 2.0 * math.acos(dot)


def _quat_slerp(a: np.ndarray, b: np.ndarray, t: float) -> np.ndarray:
    cos_ht = float(np.dot(a, b))
    bb = b
    if cos_ht < 0.0:
        cos_ht = -cos_ht
        bb = -b
    if cos_ht >= 1.0 - 1e-6:
        return _quat_norm((1.0 - t) * a + t * bb)
    ht = math.acos(_clamp(cos_ht, -1.0, 1.0))
    sin_ht = math.sin(ht)
    if abs(sin_ht) < 1e-6:
        return _quat_norm(0.5 * a + 0.5 * bb)
    wa = math.sin((1.0 - t) * ht) / sin_ht
    wb = math.sin(t * ht) / sin_ht
    return _quat_norm(wa * a + wb * bb)


def _quat_from_basis(x_b: np.ndarray, y_b: np.ndarray, z_b: np.ndarray) -> np.ndarray:
    m00, m01, m02 = x_b[0], y_b[0], z_b[0]
    m10, m11, m12 = x_b[1], y_b[1], z_b[1]
    m20, m21, m22 = x_b[2], y_b[2], z_b[2]
    tr = m00 + m11 + m22
    if tr > 0.0:
        s = 0.5 / math.sqrt(tr + 1.0)
        return _quat_norm(np.array([(m21 - m12) * s, (m02 - m20) * s, (m10 - m01) * s, 0.25 / s]))
    if m00 > m11 and m00 > m22:
        s = 2.0 * math.sqrt(1.0 + m00 - m11 - m22)
        return _quat_norm(np.array([0.25 * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s]))
    if m11 > m22:
        s = 2.0 * math.sqrt(1.0 + m11 - m00 - m22)
        return _quat_norm(np.array([(m01 + m10) / s, 0.25 * s, (m12 + m21) / s, (m02 - m20) / s]))
    s = 2.0 * math.sqrt(1.0 + m22 - m00 - m11)
    return _quat_norm(np.array([(m02 + m20) / s, (m12 + m21) / s, 0.25 * s, (m10 - m01) / s]))


def _segment_min_dist(a0: np.ndarray, b0: np.ndarray, a1: np.ndarray, b1: np.ndarray) -> float:
    r0 = b0 - a0
    r1 = b1 - a1
    dr = r1 - r0
    denom = float(np.dot(dr, dr))
    if denom < 1e-8:
        return float(np.linalg.norm(r0))
    s = _clamp(-float(np.dot(r0, dr)) / denom, 0.0, 1.0)
    return float(np.linalg.norm(r0 + s * dr))


def _vec_angle(a: np.ndarray, b: np.ndarray) -> float:
    denom = float(np.linalg.norm(a) * np.linalg.norm(b))
    if denom < 1e-12:
        return math.pi * 0.5
    return math.acos(_clamp(float(np.dot(a, b)) / denom, -1.0, 1.0))


def propagate_target_state(
    det_pos: np.ndarray,
    det_vel: np.ndarray,
    det_accel: Optional[np.ndarray],
    latency_sec: float,
    max_latency_sec: float = 0.25,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    dt = _clamp(latency_sec, 0.0, max(max_latency_sec, 0.0))
    accel = det_accel.copy() if det_accel is not None else np.zeros(3, dtype=np.float64)
    pos = det_pos + det_vel * dt + 0.5 * accel * (dt * dt)
    vel = det_vel + accel * dt
    return pos, vel, accel


def apply_fov_barrier(
    a_base: np.ndarray,
    u_r: np.ndarray,
    u_cam: np.ndarray,
    a_max: float,
    fov_half_rad: float = FOV_HALF_RAD,
    deadzone_ratio: float = 0.80,
    barrier_gain: float = 0.75,
) -> np.ndarray:
    theta_max = max(fov_half_rad, 1e-3)
    theta_on = theta_max * _clamp(deadzone_ratio, 0.0, 0.99)
    cos_theta = _clamp(float(np.dot(u_cam, u_r)), -1.0, 1.0)
    out = a_base.copy()
    if cos_theta >= math.cos(theta_on):
        return _clamp_vec(out, a_max)
    theta = math.acos(cos_theta)
    eta = _clamp((theta - theta_on) / max(theta_max - theta_on, 1e-4), 0.0, 1.0)
    pull_raw = u_r - float(np.dot(u_r, u_cam)) * u_cam
    pull_norm_sq = float(np.dot(pull_raw, pull_raw))
    if pull_norm_sq < 1e-8:
        return _clamp_vec(out, a_max)
    d_hat_pull = pull_raw / math.sqrt(pull_norm_sq)
    req_inward = barrier_gain * a_max - float(np.dot(out, d_hat_pull))
    if req_inward <= 0.0:
        return _clamp_vec(out, a_max)
    return _clamp_vec(out + (eta * eta * req_inward) * d_hat_pull, a_max)


def compute_ogl_singer_fov(
    self_pos: np.ndarray,
    self_vel: np.ndarray,
    tgt_pos: np.ndarray,
    tgt_vel: np.ndarray,
    tgt_accel: np.ndarray,
    self_accel: np.ndarray,
    self_boresight: np.ndarray,
    autopilot_tau: float = 0.095,
    t_go_min: float = 0.12,
    max_gain_mult: float = 1.85,
    singer_tau_m: float = SINGER_TAU_M,
    nav_n: float = NAV_N,
    min_eff_range: float = 0.25,
    closing_floor_ratio: float = 0.50,
) -> Dict[str, object]:
    r_vec = tgt_pos - self_pos
    dist = max(float(np.linalg.norm(r_vec)), 1e-3)
    u_r = r_vec / dist
    v_rel = tgt_vel - self_vel
    v_closing = -float(np.dot(v_rel, u_r))
    omega_los = np.cross(r_vec, v_rel) / (dist * dist)
    eff_dist = max(dist, min_eff_range)
    omega_los_cmd = np.cross(r_vec, v_rel) / (eff_dist * eff_dist)
    terminal_taper = min(1.0, dist / max(min_eff_range, 1e-3))

    self_speed = float(np.linalg.norm(self_vel))
    u_m = self_vel / self_speed if self_speed > 1e-3 else u_r.copy()
    b_norm_sq = float(np.dot(self_boresight, self_boresight))
    u_cam = self_boresight / math.sqrt(b_norm_sq) if b_norm_sq > 1e-8 else u_m

    v_closing_eff = max(v_closing, 1.0, closing_floor_ratio * self_speed)
    t_go = dist / v_closing_eff

    gamma_clamped = 1.0
    k_lag = 0.0
    s_blend = 0.0
    if autopilot_tau > 1e-4:
        x_min = max(t_go_min / autopilot_tau, 1.5)
        x_eval = max(t_go / autopilot_tau, x_min)
        e1 = math.exp(-x_eval)
        e2 = e1 * e1
        g_x = e1 + x_eval - 1.0
        x2 = x_eval * x_eval
        x3 = x2 * x_eval
        num = 2.0 * x2 * g_x
        den = 2.0 * x3 + 3.0 + 6.0 * x_eval - 6.0 * x2 - 12.0 * x_eval * e1 - 3.0 * e2
        if den > 1e-6:
            gamma_clamped = _clamp(num / den, 1.0, max(max_gain_mult, 1.0))
            k_lag = g_x / x2
        s_blend = _smoothstep((t_go - 0.25 * t_go_min) / (0.75 * t_go_min))

    n_eff = nav_n * (1.0 + s_blend * (gamma_clamped - 1.0))
    a_raw = np.cross(omega_los_cmd, u_m) * (n_eff * v_closing_eff)
    if s_blend > 0.0 and k_lag > 0.0:
        a_m_perp = self_accel - float(np.dot(self_accel, u_m)) * u_m
        a_raw = a_raw - (s_blend * n_eff * k_lag) * a_m_perp
    a_t_perp = tgt_accel - float(np.dot(tgt_accel, u_r)) * u_r
    singer_decay = math.exp(-t_go / singer_tau_m) if singer_tau_m > 1e-4 else 0.0
    a_raw = a_raw + (0.5 * n_eff * singer_decay) * a_t_perp
    a_0 = (a_raw - float(np.dot(a_raw, u_m)) * u_m) * terminal_taper
    return {
        "a_cmd": a_0,
        "omega_los": omega_los,
        "v_closing": v_closing,
        "t_go": t_go,
        "dist": dist,
        "u_r": u_r,
        "u_cam": u_cam,
        "u_m": u_m,
    }


def load_eval_fixtures(path: Optional[Path] = None) -> List[Dict]:
    fp = path or (Path(__file__).resolve().parent / "fixtures" / "eval_200_seeds.json")
    return json.loads(fp.read_text(encoding="utf-8"))["seeds"]


def sample_fixture_target(frames: np.ndarray, t: float) -> Tuple[np.ndarray, np.ndarray]:
    times = frames[:, 0]
    if t <= times[0]:
        return frames[0, 1:4].copy(), frames[0, 4:7].copy()
    if t >= times[-1]:
        dt = t - times[-1]
        pos = frames[-1, 1:4] + frames[-1, 4:7] * dt
        return pos, frames[-1, 4:7].copy()
    idx = int(np.searchsorted(times, t, side="right")) - 1
    idx = max(0, min(len(times) - 2, idx))
    t0, t1 = times[idx], times[idx + 1]
    a = (t - t0) / max(t1 - t0, 1e-9)
    pos = (1.0 - a) * frames[idx, 1:4] + a * frames[idx + 1, 1:4]
    vel = (1.0 - a) * frames[idx, 4:7] + a * frames[idx + 1, 4:7]
    return pos, vel


class Interceptor6DoFEnv:
    """Single-episode 6-DoF interceptor environment with 18-dim Body-Frame obs."""

    OBS_DIM = 18
    ACT_DIM = 3

    def __init__(self, fixtures: Optional[List[Dict]] = None, randomize: bool = False, rng: Optional[np.random.Generator] = None):
        self.fixtures = fixtures
        self.randomize = randomize
        self.rng = rng or np.random.default_rng(0)
        self.reset()

    def _sample_random_params(self) -> Dict[str, float]:
        if not self.randomize:
            return {
                "tau_att": 0.04,
                "tau_thrust": 0.055,
                "max_rate_deg": 500.0,
                "max_accel": MAX_ACCEL_DEFAULT,
                "latency_sec": 0.033,
                "cam_tilt_deg": 25.0,
            }
        u = self.rng.uniform
        return {
            "tau_att": float(u(0.032, 0.048)),
            "tau_thrust": float(u(0.044, 0.066)),
            "max_rate_deg": float(u(400.0, 600.0)),
            "max_accel": float(u(11.2, 16.8) * G),
            "latency_sec": float(u(0.020, 0.050)),
            "cam_tilt_deg": 25.0,
        }

    def _make_procedural_target(self) -> Tuple[np.ndarray, np.ndarray, float, float, np.ndarray, np.ndarray]:
        u = self.rng.uniform
        tgt_alt = float(u(46.0, 94.0))
        tgt_dist = float(u(235.0, 285.0))
        az = float(u(-0.38, 0.38))
        tgt_spawn = np.array([math.sin(az) * tgt_dist, tgt_alt, -math.cos(az) * tgt_dist], dtype=np.float64)
        obs_pos0 = np.array([0.0, 12.0, 0.0], dtype=np.float64)
        corridor = obs_pos0 - tgt_spawn
        c_len = float(np.linalg.norm(corridor))
        c_dir = corridor / c_len
        obs_speed = float(u(56.0, 64.0))
        tgt_speed = 35.0
        obs_vel0 = (tgt_spawn + 40.0 * c_dir - obs_pos0)
        obs_vel0 = obs_vel0 / float(np.linalg.norm(obs_vel0)) * obs_speed

        evade_g = float(u(0.8, 2.5))
        right = np.cross(np.array([0.0, 1.0, 0.0]), c_dir)
        right /= max(float(np.linalg.norm(right)), 1e-6)
        up = np.cross(c_dir, right)
        up /= max(float(np.linalg.norm(up)), 1e-6)

        # Lightweight non-periodic multi-sine + random phase switchback target for fast training.
        w1, w2 = float(u(1.4, 2.4)), float(u(2.7, 4.1))
        p1, p2 = float(u(0.0, 6.28)), float(u(0.0, 6.28))
        amp_lat = (5.0 + 4.5 * evade_g)
        amp_vert = (3.0 + 3.0 * evade_g)
        n_frames = 560
        dt = 1.0 / 60.0
        frames = np.zeros((n_frames, 7), dtype=np.float64)
        for i in range(n_frames):
            t = i * dt
            frac = _clamp((tgt_speed * t) / c_len, 0.0, 1.0)
            env = _smoothstep(min(frac, 0.06) / 0.06) * (1.0 - _smoothstep(frac, 0.78, 1.0))
            lat = env * amp_lat * (0.65 * math.sin(w1 * t + p1) + 0.35 * math.sin(w2 * t + p2))
            vert = env * amp_vert * (0.60 * math.cos(w1 * 1.13 * t + p2) + 0.40 * math.sin(w2 * 0.87 * t + p1))
            pos = tgt_spawn + c_dir * (tgt_speed * t) + right * lat + up * vert
            pos[1] = max(pos[1], 10.0)
            frames[i, 0] = t
            frames[i, 1:4] = pos
        frames[:-1, 4:7] = (frames[1:, 1:4] - frames[:-1, 1:4]) / dt
        frames[-1, 4:7] = frames[-2, 4:7]
        return obs_pos0, obs_vel0, obs_speed, tgt_speed, c_dir, frames

    def reset(self, fixture: Optional[Dict] = None) -> np.ndarray:
        self.params = self._sample_random_params()
        self.q_tilt = _quat_from_axis_angle(np.array([1.0, 0.0, 0.0]), math.radians(self.params["cam_tilt_deg"]))
        if fixture is not None:
            self.obs_pos = np.array(fixture["obsPos0"], dtype=np.float64)
            self.obs_vel = np.array(fixture["obsVel0"], dtype=np.float64)
            self.obs_speed = float(fixture["obsSpeed"])
            self.tgt_speed = float(fixture["tgtSpeed"])
            self.corridor_dir = np.array(fixture["corridorDir"], dtype=np.float64)
            self.tgt_frames = np.array(fixture["tgtFrames"], dtype=np.float64)
        else:
            op, ov, os_, ts_, cd, fr = self._make_procedural_target()
            self.obs_pos, self.obs_vel = op, ov
            self.obs_speed, self.tgt_speed = os_, ts_
            self.corridor_dir, self.tgt_frames = cd, fr

        self.t = 0.0
        self.q_body: Optional[np.ndarray] = None
        self.q_cam: Optional[np.ndarray] = None
        self.omega_body = np.zeros(3, dtype=np.float64)
        self.thrust = G
        self.obs_acc_actual = np.zeros(3, dtype=np.float64)
        self.obs_acc_cue = np.zeros(3, dtype=np.float64)
        self.u_cam = self.obs_vel / max(float(np.linalg.norm(self.obs_vel)), 1e-6)
        self.cue_pos, self.cue_vel = sample_fixture_target(self.tgt_frames, 0.0)
        self.cue_time = 0.0
        self.next_cue_time = 0.0
        self.next_cap_time = 0.0
        self.pending: deque = deque()
        self.est_pos: Optional[np.ndarray] = None
        self.prev_est_pos: Optional[np.ndarray] = None
        self.prev_est_time = 0.0
        self.est_vel = np.zeros(3, dtype=np.float64)
        self.prev_est_vel = np.zeros(3, dtype=np.float64)
        self.est_acc = np.zeros(3, dtype=np.float64)
        self.last_cap_time: Optional[float] = None
        self.lock_start_time: Optional[float] = None
        self.contact_time: Optional[float] = None
        self.miss_time: Optional[float] = None
        self.closest = float("inf")
        self.prev_zem = 20.0
        self.prev_u = np.zeros(3, dtype=np.float64)
        self.prev_a_base = np.zeros(3, dtype=np.float64)
        self.prev_omega_los = np.zeros(3, dtype=np.float64)
        self.prev_dist = float(np.linalg.norm(self.cue_pos - self.obs_pos))
        self.prev_vc = self.obs_speed + self.tgt_speed
        self.prev_t_go = self.prev_dist / max(self.prev_vc, 1.0)
        self.done = False
        self.last_f_des = np.array([0.0, G, 0.0], dtype=np.float64)
        return self._get_obs()

    def _step_body_6dof(self, a_cmd: np.ndarray) -> None:
        max_accel = self.params["max_accel"]
        tau_att = self.params["tau_att"]
        tau_thrust = self.params["tau_thrust"]
        max_rate_rad = math.radians(self.params["max_rate_deg"])

        f_des = np.array([a_cmd[0], a_cmd[1] + G, a_cmd[2]], dtype=np.float64)
        t_des = max(float(np.linalg.norm(f_des)), 0.25 * G)
        y_b = f_des / t_des
        self.last_f_des = y_b

        h_dir = np.array([self.obs_vel[0], 0.0, self.obs_vel[2]], dtype=np.float64)
        if float(np.dot(h_dir, h_dir)) < 1e-4:
            h_dir = np.array([0.0, 0.0, -1.0], dtype=np.float64)
        else:
            h_dir /= float(np.linalg.norm(h_dir))
        x_b = np.cross(h_dir, y_b)
        if float(np.dot(x_b, x_b)) < 1e-6:
            x_b = np.array([1.0, 0.0, 0.0], dtype=np.float64)
        else:
            x_b /= float(np.linalg.norm(x_b))
        z_b = np.cross(x_b, y_b)
        z_b /= max(float(np.linalg.norm(z_b)), 1e-9)
        q_des = _quat_from_basis(x_b, y_b, z_b)

        if self.q_body is None:
            self.q_body = q_des
            self.omega_body[:] = 0.0
        else:
            prev_q = self.q_body
            alpha_att = 1.0 - math.exp(-SIM_DT / tau_att)
            ang = _quat_angle(prev_q, q_des)
            step_frac = min(alpha_att, (max_rate_rad * SIM_DT) / ang) if ang > 1e-6 else 1.0
            self.q_body = _quat_slerp(prev_q, q_des, step_frac)
            dq = _quat_mul(_quat_conj(prev_q), self.q_body)
            if dq[3] < 0.0:
                dq = -dq
            sin_half = float(np.linalg.norm(dq[:3]))
            if sin_half > 1e-8:
                rot_ang = 2.0 * math.atan2(sin_half, dq[3])
                self.omega_body = (dq[:3] / sin_half) * (rot_ang / SIM_DT)
            else:
                self.omega_body[:] = 0.0

        alpha_t = 1.0 - math.exp(-SIM_DT / tau_thrust)
        self.thrust += (t_des - self.thrust) * alpha_t
        a_act = _quat_rotate(self.q_body, np.array([0.0, self.thrust, 0.0], dtype=np.float64))
        a_act[1] -= G
        self.obs_acc_actual = _clamp_vec(a_act, max_accel)
        self.q_cam = _quat_norm(_quat_mul(self.q_body, self.q_tilt))
        u_c = _quat_rotate(self.q_cam, np.array([0.0, 0.0, -1.0], dtype=np.float64))
        self.u_cam = u_c / max(float(np.linalg.norm(u_c)), 1e-9)

    def _get_obs(self) -> np.ndarray:
        """All 3D vectors rotated strictly into the interceptor Body Frame."""
        q_inv = _quat_conj(self.q_body) if self.q_body is not None else np.array([0.0, 0.0, 0.0, 1.0])
        y_body_w = _quat_rotate(self.q_body, np.array([0.0, 1.0, 0.0])) if self.q_body is not None else np.array([0.0, 1.0, 0.0])
        e_att_b = _quat_rotate(q_inv, self.last_f_des - y_body_w)
        omega_max = math.radians(500.0)
        omega_b = np.clip(self.omega_body / omega_max, -2.0, 2.0)
        omega_los_b = np.clip(_quat_rotate(q_inv, self.prev_omega_los) / 4.0, -3.0, 3.0)
        a_max = self.params["max_accel"]
        a_base_b = np.clip(_quat_rotate(q_inv, self.prev_a_base) / a_max, -1.5, 1.5)
        da_prev_b = np.clip(_quat_rotate(q_inv, self.prev_u * RESIDUAL_MAX_ACCEL) / a_max, -1.0, 1.0)
        r_norm = _clamp(self.prev_dist / 35.0, 0.0, 8.0)
        vc_norm = _clamp(self.prev_vc / 100.0, -1.0, 2.0)
        tgo_norm = _clamp(self.prev_t_go / 1.5, 0.0, 2.0)
        return np.concatenate([
            e_att_b,           # 0..2
            omega_b,           # 3..5
            [r_norm, vc_norm], # 6..7
            omega_los_b,       # 8..10
            [tgo_norm],        # 11
            a_base_b,          # 12..14
            da_prev_b,         # 15..17
        ]).astype(np.float32)

    def _sim_substep(self, residual_u_body: np.ndarray) -> Tuple[bool, bool, float]:
        t = self.t
        max_accel = self.params["max_accel"]
        latency = self.params["latency_sec"]
        tgt_pos, tgt_vel = sample_fixture_target(self.tgt_frames, t)

        obs_axis = self.obs_vel / max(float(np.linalg.norm(self.obs_vel)), 1e-6)
        body_fwd = _quat_rotate(self.q_body, np.array([0.0, 0.0, -1.0])) if self.q_body is not None else obs_axis
        nose = self.obs_pos + body_fwd * NOSE_OFFSET
        to_tgt = tgt_pos - nose
        true_range = float(np.linalg.norm(tgt_pos - self.obs_pos))
        off_deg = math.degrees(_vec_angle(self.u_cam, to_tgt))
        in_angle = off_deg <= 80.0 + 1e-6
        in_range = true_range <= MAX_VISION_RANGE
        inside_fov = in_angle and in_range

        if not in_range and t + 1e-9 >= self.next_cue_time:
            self.cue_pos = tgt_pos.copy()
            self.cue_vel = self.corridor_dir * (self.tgt_speed * 0.52) + tgt_vel * 0.48
            self.cue_time = t
            self.next_cue_time += 0.20

        if t + 1e-9 >= self.next_cap_time:
            if inside_fov:
                self.pending.append((t, t + latency, tgt_pos.copy()))
            self.next_cap_time += 1.0 / 30.0

        while self.pending and self.pending[0][1] <= t + 1e-9:
            cap_t, _, sample_pos = self.pending.popleft()
            if self.est_pos is not None:
                dt_est = cap_t - self.prev_est_time
                if dt_est > 0.005:
                    raw_vel = _clamp_vec((sample_pos - self.prev_est_pos) / dt_est, 60.0)
                    self.prev_est_vel = self.est_vel.copy()
                    if float(np.dot(self.est_vel, self.est_vel)) < 1e-3:
                        self.est_vel = raw_vel
                    else:
                        self.est_vel = self.est_vel + 0.45 * (raw_vel - self.est_vel)
                    raw_acc = _clamp_vec((self.est_vel - self.prev_est_vel) / dt_est, 4.5 * G)
                    self.est_acc = self.est_acc + 0.22 * (raw_acc - self.est_acc)
            else:
                self.est_vel = self.cue_vel.copy()
            self.prev_est_pos = sample_pos.copy()
            self.prev_est_time = cap_t
            self.est_pos = sample_pos.copy()
            self.last_cap_time = cap_t

        prop = None
        if self.est_pos is not None and self.last_cap_time is not None:
            age = min(0.25, max(0.0, t - self.last_cap_time))
            prop = propagate_target_state(self.est_pos, self.est_vel, self.est_acc, age, 0.25)

        cue_age = min(0.5, max(0.0, t - self.cue_time))
        cue_pred = self.cue_pos + self.cue_vel * cue_age
        r_cue = cue_pred - self.obs_pos
        d_cue = max(float(np.linalg.norm(r_cue)), 1.0)
        u_cue = r_cue / d_cue
        v_rel_cue = self.cue_vel - self.obs_vel
        closing_cue = -float(np.dot(v_rel_cue, u_cue))
        omega_cue = np.cross(r_cue, v_rel_cue) / (d_cue * d_cue)
        vc_cue = max(closing_cue, self.obs_speed * 0.72)
        perp_cue = u_cue - float(np.dot(u_cue, obs_axis)) * obs_axis
        a_cue = np.cross(omega_cue, obs_axis) * (4.2 * vc_cue) + 14.0 * perp_cue
        a_cue = _clamp_vec(a_cue - float(np.dot(a_cue, obs_axis)) * obs_axis, max_accel * 0.85)
        self.obs_acc_cue = a_cue

        coast_active = (
            not inside_fov and prop is not None
            and true_range <= 12.0 and self.last_cap_time is not None
            and (t - self.last_cap_time) <= 0.25
        )
        if (inside_fov or coast_active) and prop is not None:
            if self.lock_start_time is None:
                self.lock_start_time = t
            blend = _smoothstep((t - self.lock_start_time) / 0.20, 0.0, 1.0)
            ogl = compute_ogl_singer_fov(
                self.obs_pos, self.obs_vel, prop[0], prop[1], prop[2],
                self.obs_acc_actual, self.u_cam,
                autopilot_tau=self.params["tau_thrust"] + self.params["tau_att"],
            )
            a_base = ogl["a_cmd"] * blend + a_cue * (1.0 - blend)
            a_base = a_base - float(np.dot(a_base, obs_axis)) * obs_axis
            # Add residual in world frame (rotated from Body Frame action) before KKT FOV barrier.
            if self.q_body is not None and float(np.dot(residual_u_body, residual_u_body)) > 0.0:
                da_w = _quat_rotate(self.q_body, residual_u_body * RESIDUAL_MAX_ACCEL)
                a_base = a_base + (da_w - float(np.dot(da_w, obs_axis)) * obs_axis)
            a_cmd = apply_fov_barrier(a_base, ogl["u_r"], ogl["u_cam"], max_accel)
            self.prev_a_base = a_base
            self.prev_omega_los = ogl["omega_los"]
            self.prev_dist = true_range
            self.prev_vc = float(ogl["v_closing"])
            self.prev_t_go = float(ogl["t_go"])
        else:
            self.lock_start_time = None
            a_cmd = a_cue
            self.prev_a_base = a_cue
            self.prev_omega_los = omega_cue
            self.prev_dist = true_range
            self.prev_vc = closing_cue
            self.prev_t_go = true_range / max(closing_cue, 1.0)

        self._step_body_6dof(a_cmd)

        prev_obs = self.obs_pos.copy()
        prev_tgt = tgt_pos.copy()
        next_tgt, _ = sample_fixture_target(self.tgt_frames, t + SIM_DT)

        self.obs_vel = self.obs_vel + self.obs_acc_actual * SIM_DT
        vn = float(np.linalg.norm(self.obs_vel))
        if vn > 1e-2:
            self.obs_vel = self.obs_vel * (self.obs_speed / vn)
        self.obs_pos = self.obs_pos + self.obs_vel * SIM_DT
        if self.obs_pos[1] < 3.0:
            self.obs_pos[1] = 3.0
            if self.obs_vel[1] < 0.0:
                self.obs_vel[1] = abs(self.obs_vel[1]) * 0.3

        step_closest = _segment_min_dist(prev_obs, prev_tgt, self.obs_pos, next_tgt)
        if step_closest < self.closest:
            self.closest = step_closest
        self.t += SIM_DT

        if self.t > 0.5 and step_closest <= INTERCEPT_RADIUS:
            self.contact_time = self.t
            self.done = True
        elif self.t > 0.5 and self.closest <= 30.0 and step_closest > self.closest + 1.5:
            self.miss_time = self.t
            self.done = True
        elif self.t >= 11.8:
            self.miss_time = self.t
            self.done = True

        r_now = next_tgt - self.obs_pos
        v_rel_now = tgt_vel - self.obs_vel
        vc_now = max(-float(np.dot(v_rel_now, r_now)) / max(float(np.linalg.norm(r_now)), 1.0), 1.0)
        tgo_now = float(np.linalg.norm(r_now)) / vc_now
        zem = float(np.linalg.norm(r_now + v_rel_now * tgo_now))
        return inside_fov, self.done, zem

    def step(self, action_u_body: np.ndarray) -> Tuple[np.ndarray, float, bool, Dict]:
        u = np.clip(np.asarray(action_u_body, dtype=np.float64), -1.0, 1.0)
        reward = 0.0
        for _ in range(RL_DECIMATION):
            inside_fov, done, zem = self._sim_substep(u)
            if self.prev_dist <= 35.0:
                reward += 0.2 * (self.prev_zem - zem) / 10.0
                if not inside_fov and self.prev_dist > 12.0:
                    reward -= 0.05 / RL_DECIMATION
            self.prev_zem = zem
            if done:
                break
        reward -= 0.02 * float(np.dot(u, u))
        du = u - self.prev_u
        reward -= 0.03 * float(np.dot(du, du))
        self.prev_u = u.copy()

        if self.done:
            if self.contact_time is not None:
                reward += 10.0
            else:
                reward -= 5.0 + 0.5 * _clamp(self.closest - 2.0, 0.0, 15.0)
        return self._get_obs(), float(reward), self.done, {
            "hit": self.contact_time is not None,
            "closest": self.closest,
            "t": self.contact_time if self.contact_time is not None else self.miss_time,
        }


def evaluate_policy(policy_fn=None, fixtures: Optional[List[Dict]] = None) -> Dict:
    fx = fixtures if fixtures is not None else load_eval_fixtures()
    env = Interceptor6DoFEnv(randomize=False)
    zero_u = np.zeros(3, dtype=np.float64)
    hits = 0
    sum_miss = 0.0
    max_miss = 0.0
    max_diff = 0.0
    seed_1168 = None
    for row in fx:
        obs = env.reset(fixture=row)
        while not env.done:
            u = policy_fn(obs) if policy_fn is not None else zero_u
            obs, _, _, _ = env.step(u)
        hit = env.contact_time is not None
        if hit:
            hits += 1
        sum_miss += env.closest
        max_miss = max(max_miss, env.closest)
        diff = abs(env.closest - row["jsBaseline"]["closest"])
        max_diff = max(max_diff, diff)
        if row["seed"] == 1168:
            seed_1168 = {"py": env.closest, "js": row["jsBaseline"]["closest"], "diff": diff}
    return {
        "hits": hits,
        "count": len(fx),
        "avg_miss": sum_miss / len(fx),
        "max_miss": max_miss,
        "max_diff_vs_js": max_diff,
        "seed_1168": seed_1168,
    }


if __name__ == "__main__":
    if "--verify" in sys.argv:
        res = evaluate_policy(policy_fn=None)
        print(f"PY_BASELINE hits={res['hits']}/{res['count']} ({100.0 * res['hits'] / res['count']:.1f}%) "
              f"avg={res['avg_miss']:.2f}m max={res['max_miss']:.2f}m max_diff_vs_js={res['max_diff_vs_js']:.4f}m")
        print(f"SEED_1168 py={res['seed_1168']['py']:.4f}m js={res['seed_1168']['js']:.4f}m diff={res['seed_1168']['diff']:.4f}m")
        assert res["hits"] == 110, f"Expected 110/200 hits, got {res['hits']}"
        assert res["seed_1168"]["diff"] <= 0.05, f"seed 1168 mismatch > 0.05m: {res['seed_1168']}"
        print("GATE_PASS: 1:1 JS baseline reproduced!")
