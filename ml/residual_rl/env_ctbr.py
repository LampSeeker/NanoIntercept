"""Residual CTBR (Delta omega_x, omega_y, omega_z, Delta T) 6-DoF environment.

- Action (4-dim u in [-1, 1]^4):
    delta_omega_body = u[:3] * 180 deg/s (pi rad/s)
    delta_thrust     = u[3]  * 3.5 G
  Added to nominal OGL_SINGER_FOV attitude/thrust command, then clamped to (500 deg/s, 14 G).
- Observation (20-dim, all 3D vectors rotated into Body Frame):
    0..2  e_att_b
    3..5  omega_body / (500 deg/s)
    6..7  R / 35, V_c / 100
    8..10 omega_los_b / 4.0
    11    t_go / 1.5
    12..14 a_base_b / (14 G)
    15    r_fov = theta_err / theta_fov_max
    16..19 prev_u (4-dim previous residual action)
- Proactive 75% FOV boundary penalty:
    r_fov > 0.75 => -0.08 * ((r_fov - 0.75) / 0.25)^2 per RL step.
"""

from __future__ import annotations

import math
import sys
from collections import deque
from typing import Dict, List, Optional, Tuple

import numpy as np

from env_6dof import (
    FOV_HALF_RAD,
    G,
    INTERCEPT_RADIUS,
    MAX_ACCEL_DEFAULT,
    MAX_VISION_RANGE,
    NOSE_OFFSET,
    RL_DECIMATION,
    SIM_DT,
    _clamp,
    _clamp_vec,
    _quat_angle,
    _quat_conj,
    _quat_from_axis_angle,
    _quat_from_basis,
    _quat_mul,
    _quat_norm,
    _quat_rotate,
    _quat_slerp,
    _segment_min_dist,
    _smoothstep,
    _vec_angle,
    apply_fov_barrier,
    compute_ogl_singer_fov,
    load_eval_fixtures,
    propagate_target_state,
    sample_fixture_target,
)

DELTA_OMEGA_MAX_RAD = math.pi          # +/- 180 deg/s
DELTA_THRUST_MAX = 3.5 * G             # +/- 3.5 G


class InterceptorCTBREnv:
    OBS_DIM = 20
    ACT_DIM = 4

    def __init__(self, randomize: bool = False, rng: Optional[np.random.Generator] = None):
        self.randomize = randomize
        self.rng = rng or np.random.default_rng(0)
        self.reset()

    def _sample_params(self) -> Dict[str, float]:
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
        obs_vel0 = tgt_spawn + 40.0 * c_dir - obs_pos0
        obs_vel0 = obs_vel0 / float(np.linalg.norm(obs_vel0)) * obs_speed

        evade_g = float(u(0.8, 2.5))
        right = np.cross(np.array([0.0, 1.0, 0.0]), c_dir)
        right /= max(float(np.linalg.norm(right)), 1e-6)
        up = np.cross(c_dir, right)
        up /= max(float(np.linalg.norm(up)), 1e-6)

        w1, w2 = float(u(1.4, 2.4)), float(u(2.7, 4.1))
        p1, p2 = float(u(0.0, 6.28)), float(u(0.0, 6.28))
        amp_lat = 5.0 + 4.5 * evade_g
        amp_vert = 3.0 + 3.0 * evade_g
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
        self.params = self._sample_params()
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
        self.omega_body = np.zeros(3, dtype=np.float64)
        self.thrust = G
        self.obs_acc_actual = np.zeros(3, dtype=np.float64)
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
        self.prev_u = np.zeros(4, dtype=np.float64)
        self.prev_a_base = np.zeros(3, dtype=np.float64)
        self.prev_omega_los = np.zeros(3, dtype=np.float64)
        self.prev_dist = float(np.linalg.norm(self.cue_pos - self.obs_pos))
        self.prev_vc = self.obs_speed + self.tgt_speed
        self.prev_t_go = self.prev_dist / max(self.prev_vc, 1.0)
        self.prev_r_fov = 0.0
        self.last_f_des = np.array([0.0, 1.0, 0.0], dtype=np.float64)
        self.done = False
        return self._get_obs()

    def _step_body_ctbr(self, a_cmd: np.ndarray, delta_omega_b: np.ndarray, delta_thrust: float) -> None:
        max_accel = self.params["max_accel"]
        tau_att = self.params["tau_att"]
        tau_thrust = self.params["tau_thrust"]
        max_rate_rad = math.radians(self.params["max_rate_deg"])

        f_des = np.array([a_cmd[0], a_cmd[1] + G, a_cmd[2]], dtype=np.float64)
        t_base = max(float(np.linalg.norm(f_des)), 0.25 * G)
        y_b = f_des / t_base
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
            q_nom = _quat_slerp(prev_q, q_des, step_frac)
            dq = _quat_mul(_quat_conj(prev_q), q_nom)
            if dq[3] < 0.0:
                dq = -dq
            sin_half = float(np.linalg.norm(dq[:3]))
            if sin_half > 1e-8:
                rot_ang = 2.0 * math.atan2(sin_half, dq[3])
                omega_base = (dq[:3] / sin_half) * (rot_ang / SIM_DT)
            else:
                omega_base = np.zeros(3, dtype=np.float64)

            # Residual CTBR: add Delta omega in body frame, then clamp to physical rate limit.
            if float(np.dot(delta_omega_b, delta_omega_b)) < 1e-12:
                self.omega_body = omega_base
                self.q_body = q_nom
            else:
                omega_cmd = _clamp_vec(omega_base + delta_omega_b, max_rate_rad)
                self.omega_body = omega_cmd
                w_norm = float(np.linalg.norm(omega_cmd))
                if w_norm > 1e-8:
                    dq_cmd = _quat_from_axis_angle(omega_cmd / w_norm, w_norm * SIM_DT)
                    self.q_body = _quat_norm(_quat_mul(prev_q, dq_cmd))
                else:
                    self.q_body = prev_q

        # Residual thrust: add Delta T, clamp to physical [0.25 G, max_accel].
        t_cmd = _clamp(t_base + delta_thrust, 0.25 * G, max_accel)
        alpha_t = 1.0 - math.exp(-SIM_DT / tau_thrust)
        self.thrust += (t_cmd - self.thrust) * alpha_t
        a_act = _quat_rotate(self.q_body, np.array([0.0, self.thrust, 0.0], dtype=np.float64))
        a_act[1] -= G
        self.obs_acc_actual = _clamp_vec(a_act, max_accel)
        q_cam = _quat_norm(_quat_mul(self.q_body, self.q_tilt))
        u_c = _quat_rotate(q_cam, np.array([0.0, 0.0, -1.0], dtype=np.float64))
        self.u_cam = u_c / max(float(np.linalg.norm(u_c)), 1e-9)

    def _get_obs(self) -> np.ndarray:
        q_inv = _quat_conj(self.q_body) if self.q_body is not None else np.array([0.0, 0.0, 0.0, 1.0])
        y_body_w = _quat_rotate(self.q_body, np.array([0.0, 1.0, 0.0])) if self.q_body is not None else np.array([0.0, 1.0, 0.0])
        e_att_b = _quat_rotate(q_inv, self.last_f_des - y_body_w)
        omega_max = math.radians(500.0)
        omega_b = np.clip(self.omega_body / omega_max, -2.0, 2.0)
        omega_los_b = np.clip(_quat_rotate(q_inv, self.prev_omega_los) / 4.0, -3.0, 3.0)
        a_max = self.params["max_accel"]
        a_base_b = np.clip(_quat_rotate(q_inv, self.prev_a_base) / a_max, -1.5, 1.5)
        r_norm = _clamp(self.prev_dist / 35.0, 0.0, 8.0)
        vc_norm = _clamp(self.prev_vc / 100.0, -1.0, 2.0)
        tgo_norm = _clamp(self.prev_t_go / 1.5, 0.0, 2.0)
        r_fov_norm = _clamp(self.prev_r_fov, 0.0, 1.5)
        return np.concatenate([
            e_att_b,           # 0..2
            omega_b,           # 3..5
            [r_norm, vc_norm], # 6..7
            omega_los_b,       # 8..10
            [tgo_norm],        # 11
            a_base_b,          # 12..14
            [r_fov_norm],      # 15
            self.prev_u,       # 16..19 (4-dim previous CTBR residual)
        ]).astype(np.float32)

    def _sim_substep(self, u_act: np.ndarray) -> Tuple[bool, float, bool, float]:
        t = self.t
        max_accel = self.params["max_accel"]
        latency = self.params["latency_sec"]
        tgt_pos, tgt_vel = sample_fixture_target(self.tgt_frames, t)

        obs_axis = self.obs_vel / max(float(np.linalg.norm(self.obs_vel)), 1e-6)
        body_fwd = _quat_rotate(self.q_body, np.array([0.0, 0.0, -1.0])) if self.q_body is not None else obs_axis
        nose = self.obs_pos + body_fwd * NOSE_OFFSET
        to_tgt = tgt_pos - nose
        true_range = float(np.linalg.norm(tgt_pos - self.obs_pos))
        off_rad = _vec_angle(self.u_cam, to_tgt)
        r_fov = off_rad / FOV_HALF_RAD
        self.prev_r_fov = r_fov
        in_angle = math.degrees(off_rad) <= 80.0 + 1e-6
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

        coast_active = (
            not inside_fov and prop is not None
            and true_range <= 12.0 and self.last_cap_time is not None
            and (t - self.last_cap_time) <= 0.25
        )
        active = (inside_fov or coast_active) and prop is not None
        if active:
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
            a_cmd = apply_fov_barrier(a_base, ogl["u_r"], ogl["u_cam"], max_accel)
            self.prev_a_base = a_base
            self.prev_omega_los = ogl["omega_los"]
            self.prev_dist = true_range
            self.prev_vc = float(ogl["v_closing"])
            self.prev_t_go = float(ogl["t_go"])
            delta_omega_b = u_act[:3] * DELTA_OMEGA_MAX_RAD
            delta_thrust = float(u_act[3]) * DELTA_THRUST_MAX
        else:
            self.lock_start_time = None
            a_cmd = a_cue
            self.prev_a_base = a_cue
            self.prev_omega_los = omega_cue
            self.prev_dist = true_range
            self.prev_vc = closing_cue
            self.prev_t_go = true_range / max(closing_cue, 1.0)
            delta_omega_b = np.zeros(3, dtype=np.float64)
            delta_thrust = 0.0

        self._step_body_ctbr(a_cmd, delta_omega_b, delta_thrust)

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
        return active, r_fov, self.done, zem

    def step(self, action_u: np.ndarray) -> Tuple[np.ndarray, float, bool, Dict]:
        u = np.clip(np.asarray(action_u, dtype=np.float64), -1.0, 1.0)
        reward = 0.0
        last_r_fov = self.prev_r_fov
        was_active = False
        for _ in range(RL_DECIMATION):
            active, r_fov, done, zem = self._sim_substep(u)
            last_r_fov = r_fov
            was_active = was_active or active
            if self.prev_dist <= 35.0:
                reward += 0.25 * (self.prev_zem - zem) / 10.0
            self.prev_zem = zem
            if done:
                break

        if was_active:
            # Proactive 75% FOV boundary penalty (continuous quadratic ramp).
            if last_r_fov > 0.75:
                pen_t = (last_r_fov - 0.75) / 0.25
                reward -= 0.08 * (pen_t * pen_t)
            reward -= 0.015 * float(np.dot(u, u))
            du = u - self.prev_u
            reward -= 0.025 * float(np.dot(du, du))
        self.prev_u = u.copy()

        if self.done:
            if self.contact_time is not None:
                reward += 10.0
            else:
                reward -= 5.0 + 0.5 * _clamp(self.closest - 2.0, 0.0, 15.0)
        return self._get_obs(), float(reward), self.done, {
            "hit": self.contact_time is not None,
            "closest": self.closest,
        }


def evaluate_ctbr_policy(policy_fn=None, fixtures: Optional[List[Dict]] = None) -> Dict:
    fx = fixtures if fixtures is not None else load_eval_fixtures()
    env = InterceptorCTBREnv(randomize=False)
    zero_u = np.zeros(4, dtype=np.float64)
    hits = 0
    sum_miss = 0.0
    max_miss = 0.0
    for row in fx:
        obs = env.reset(fixture=row)
        while not env.done:
            u = policy_fn(obs) if policy_fn is not None else zero_u
            obs, _, _, _ = env.step(u)
        if env.contact_time is not None:
            hits += 1
        sum_miss += env.closest
        max_miss = max(max_miss, env.closest)
    return {"hits": hits, "count": len(fx), "avg_miss": sum_miss / len(fx), "max_miss": max_miss}


if __name__ == "__main__":
    if "--verify" in sys.argv:
        res = evaluate_ctbr_policy(None)
        print(f"CTBR_BASELINE hits={res['hits']}/{res['count']} ({100.0 * res['hits'] / res['count']:.1f}%) "
              f"avg={res['avg_miss']:.3f}m max={res['max_miss']:.2f}m")
        assert 109 <= res["hits"] <= 111, f"Expected ~110/200 baseline, got {res['hits']}"
        print("CTBR_GATE_PASS: baseline reproduced!")
