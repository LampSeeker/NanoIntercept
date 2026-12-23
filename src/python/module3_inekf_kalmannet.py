"""Module 3: 3D spatial projection, ego-motion compensation, SE_2(3) InEKF, and KalmanNet."""

from __future__ import annotations

from typing import Optional, Sequence, Tuple

import numpy as np

try:
    import torch
    import torch.nn as nn

    HAS_TORCH = True
except ImportError:  # pragma: no cover - optional runtime dependency
    torch = None
    nn = None
    HAS_TORCH = False


def skew(v: Sequence[float]) -> np.ndarray:
    """Convert a 3D vector ``v`` into a 3x3 skew-symmetric matrix ``[v]_x``."""
    v0, v1, v2 = float(v[0]), float(v[1]), float(v[2])
    return np.array(
        [
            [0.0, -v2, v1],
            [v2, 0.0, -v0],
            [-v1, v0, 0.0],
        ],
        dtype=np.float64,
    )


def _so3_exp_and_left_jacobian(phi: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Closed-form SO(3) exponential map and left Jacobian ``J_l(phi)``."""
    theta = float(np.linalg.norm(phi))
    phi_hat = skew(phi)
    phi_hat_sq = phi_hat @ phi_hat
    eye3 = np.eye(3, dtype=np.float64)

    if theta < 1e-7:
        rot = eye3 + phi_hat + 0.5 * phi_hat_sq
        j_l = eye3 + 0.5 * phi_hat + (1.0 / 6.0) * phi_hat_sq
    else:
        sin_t = np.sin(theta)
        cos_t = np.cos(theta)
        c1 = sin_t / theta
        c2 = (1.0 - cos_t) / (theta ** 2)
        c3 = (theta - sin_t) / (theta ** 3)
        rot = eye3 + c1 * phi_hat + c2 * phi_hat_sq
        j_l = eye3 + c2 * phi_hat + c3 * phi_hat_sq
    return rot, j_l


def exp_se23(xi: Sequence[float]) -> np.ndarray:
    """Exact closed-form exponential map from 9D Lie algebra ``xi = [d_phi, dv, dp]`` to 5x5 ``SE_2(3)``."""
    xi_arr = np.asarray(xi, dtype=np.float64)
    if xi_arr.shape != (9,):
        raise ValueError(f"Expected 9D Lie algebra vector, got shape {xi_arr.shape}")

    rot, j_l = _so3_exp_and_left_jacobian(xi_arr[:3])
    out = np.eye(5, dtype=np.float64)
    out[:3, :3] = rot
    out[:3, 3] = j_l @ xi_arr[3:6]
    out[:3, 4] = j_l @ xi_arr[6:9]
    return out


def log_se23(mat: np.ndarray) -> np.ndarray:
    """Logarithm map from 5x5 ``SE_2(3)`` matrix to 9D Lie algebra vector ``[d_phi, dv, dp]``."""
    x = np.asarray(mat, dtype=np.float64)
    if x.shape != (5, 5):
        raise ValueError(f"Expected 5x5 SE_2(3) matrix, got shape {x.shape}")

    rot = x[:3, :3]
    trace_val = float(np.clip((np.trace(rot) - 1.0) * 0.5, -1.0, 1.0))
    theta = float(np.arccos(trace_val))

    if theta < 1e-7:
        phi_hat = 0.5 * (rot - rot.T)
        phi = np.array([phi_hat[2, 1], phi_hat[0, 2], phi_hat[1, 0]], dtype=np.float64)
        j_l_inv = np.eye(3, dtype=np.float64) - 0.5 * phi_hat + (1.0 / 12.0) * (phi_hat @ phi_hat)
    else:
        phi_hat = (theta / (2.0 * np.sin(theta))) * (rot - rot.T)
        phi = np.array([phi_hat[2, 1], phi_hat[0, 2], phi_hat[1, 0]], dtype=np.float64)
        half_theta = 0.5 * theta
        cot_half = np.cos(half_theta) / np.sin(half_theta)
        c = (1.0 - theta * 0.5 * cot_half) / (theta ** 2)
        j_l_inv = np.eye(3, dtype=np.float64) - 0.5 * phi_hat + c * (phi_hat @ phi_hat)

    dv = j_l_inv @ x[:3, 3]
    dp = j_l_inv @ x[:3, 4]
    return np.concatenate([phi, dv, dp])


def compensate_shutter_imu_rotation(
    self_rot_world: np.ndarray,
    omega_self: Optional[Sequence[float]] = None,
    shutter_dt: float = 0.0,
) -> np.ndarray:
    """Align IMU rotation to camera shutter timestamp via ``R_self * exp([omega * dt]_x)``."""
    rot = np.asarray(self_rot_world, dtype=np.float64)
    if omega_self is None or abs(shutter_dt) < 1e-9:
        return rot
    delta_phi = np.asarray(omega_self, dtype=np.float64) * float(shutter_dt)
    delta_rot, _ = _so3_exp_and_left_jacobian(delta_phi)
    return rot @ delta_rot


class TargetInEKF:
    """Right-Invariant EKF on ``SE_2(3)`` for bearing-only + apparent-depth 3D target tracking."""

    def __init__(
        self,
        fx: float = 600.0,
        fy: float = 600.0,
        cx: float = 320.0,
        cy: float = 240.0,
        target_real_width: float = 0.45,
        cam_to_body_rot: Optional[np.ndarray] = None,
    ):
        self.fx = float(fx)
        self.fy = float(fy)
        self.cx = float(cx)
        self.cy = float(cy)
        self.W_real = float(target_real_width)
        self.R_c_b = (
            np.eye(3, dtype=np.float64)
            if cam_to_body_rot is None
            else np.asarray(cam_to_body_rot, dtype=np.float64)
        )

        self.X = np.eye(5, dtype=np.float64)
        self.P = np.diag([0.1, 0.1, 0.1, 5.0, 5.0, 5.0, 2.0, 2.0, 2.0])
        self.Q = np.diag([0.05, 0.05, 0.05, 1.5, 1.5, 1.5, 0.2, 0.2, 0.2])
        self.initialized = False

        self.prev_obs: Optional[np.ndarray] = None
        self.prev_dx = np.zeros(9, dtype=np.float64)
        self.prev_state_vec = np.zeros(9, dtype=np.float64)
        self.prev_dx_evol = np.zeros(9, dtype=np.float64)

    def reset(self) -> None:
        self.X = np.eye(5, dtype=np.float64)
        self.P = np.diag([0.1, 0.1, 0.1, 5.0, 5.0, 5.0, 2.0, 2.0, 2.0])
        self.initialized = False
        self.prev_obs = None
        self.prev_dx.fill(0.0)
        self.prev_state_vec.fill(0.0)
        self.prev_dx_evol.fill(0.0)

    def pixel_to_world_bearing_and_depth(
        self,
        uv: Sequence[float],
        w_px: float,
        self_rot_world: np.ndarray,
        omega_self: Optional[Sequence[float]] = None,
        shutter_dt: float = 0.0,
    ) -> Tuple[np.ndarray, float]:
        """Back-project pixel ``(u, v)`` and box width into world bearing ``b_w`` and initial depth."""
        u, v = float(uv[0]), float(uv[1])
        p_norm = np.array([(u - self.cx) / self.fx, (v - self.cy) / self.fy, 1.0], dtype=np.float64)
        b_cam = p_norm / np.linalg.norm(p_norm)
        rot_aligned = compensate_shutter_imu_rotation(self_rot_world, omega_self=omega_self, shutter_dt=shutter_dt)
        b_world = rot_aligned @ self.R_c_b @ b_cam
        b_world /= max(float(np.linalg.norm(b_world)), 1e-9)
        est_depth = (self.fx * self.W_real) / max(float(w_px), 1.0)
        return b_world, est_depth

    def predict(self, dt: float) -> None:
        """Propagate ``SE_2(3)`` state and state-independent error covariance."""
        v = self.X[:3, 3].copy()
        p = self.X[:3, 4].copy()

        self.X[:3, 4] = p + v * dt

        a_mat = np.zeros((9, 9), dtype=np.float64)
        a_mat[6:9, 3:6] = np.eye(3, dtype=np.float64)
        phi = np.eye(9, dtype=np.float64) + a_mat * dt
        self.P = phi @ self.P @ phi.T + self.Q * dt

    def update(
        self,
        uv: Sequence[float],
        w_px: float,
        self_pos_world: Sequence[float],
        self_rot_world: np.ndarray,
        dt: float = 0.02,
        latency_sec: float = 0.035,
        omega_self: Optional[Sequence[float]] = None,
        shutter_dt: float = 0.0,
        target_accel_est: Optional[Sequence[float]] = None,
        kalman_net: Optional["KalmanNetGainEstimatorNumpy"] = None,
    ) -> Tuple[np.ndarray, np.ndarray]:
        """Run bearing + depth measurement update and latency-compensated future prediction."""
        self_pos = np.asarray(self_pos_world, dtype=np.float64)
        b_world, est_depth = self.pixel_to_world_bearing_and_depth(
            uv, w_px, self_rot_world, omega_self=omega_self, shutter_dt=shutter_dt
        )
        z_pos_world = self_pos + est_depth * b_world
        obs_vec = np.concatenate([b_world, [est_depth]])

        if not self.initialized:
            self.X[:3, 4] = z_pos_world
            self.initialized = True
            self.prev_obs = obs_vec
            self.prev_state_vec = np.concatenate([np.zeros(3), self.X[:3, 3], self.X[:3, 4]])
            return z_pos_world.copy(), np.zeros(3, dtype=np.float64)

        self.predict(dt)

        p_pred = self.X[:3, 4]
        rel_p = p_pred - self_pos
        dist = max(float(np.linalg.norm(rel_p)), 1e-3)
        b_pred = rel_p / dist

        res_bearing = b_world - b_pred
        res_depth = np.array([est_depth - dist], dtype=np.float64)
        innovation = np.concatenate([res_bearing, res_depth])
        delta_obs = obs_vec - self.prev_obs if self.prev_obs is not None else np.zeros(4, dtype=np.float64)

        proj_perp = (np.eye(3, dtype=np.float64) - np.outer(b_pred, b_pred)) / dist
        h_mat = np.zeros((4, 9), dtype=np.float64)
        h_mat[:3, 6:9] = proj_perp
        h_mat[3, 6:9] = b_pred

        r_cov = np.diag([0.005, 0.005, 0.005, max(0.5, 0.15 * dist)])
        if kalman_net is not None:
            k_gain = kalman_net.step(innovation, delta_obs, self.prev_dx, self.prev_dx_evol)
        else:
            s_mat = h_mat @ self.P @ h_mat.T + r_cov
            k_gain = self.P @ h_mat.T @ np.linalg.inv(s_mat)

        xi = k_gain @ innovation
        self.X = exp_se23(xi) @ self.X
        i_kh = np.eye(9, dtype=np.float64) - k_gain @ h_mat
        self.P = i_kh @ self.P @ i_kh.T + k_gain @ r_cov @ k_gain.T

        cur_state_vec = np.concatenate([np.zeros(3), self.X[:3, 3], self.X[:3, 4]])
        self.prev_dx = xi.copy()
        self.prev_dx_evol = cur_state_vec - self.prev_state_vec
        self.prev_state_vec = cur_state_vec
        self.prev_obs = obs_vec

        est_pos = self.X[:3, 4].copy()
        est_vel = self.X[:3, 3].copy()
        future_pos = est_pos + est_vel * float(latency_sec)
        if target_accel_est is not None:
            acc = np.asarray(target_accel_est, dtype=np.float64)
            future_pos = future_pos + 0.5 * acc * (float(latency_sec) ** 2)
        return future_pos, est_vel


class KalmanNetGainEstimatorNumpy:
    """Pure-NumPy GRU Kalman Gain predictor matching ``KalmanNetGainEstimator``."""

    def __init__(
        self,
        state_dim: int = 9,
        obs_dim: int = 4,
        hidden_dim: int = 64,
        include_state_evol: bool = False,
        seed: int = 42,
    ):
        self.state_dim = state_dim
        self.obs_dim = obs_dim
        self.hidden_dim = hidden_dim
        self.include_state_evol = include_state_evol
        in_dim = obs_dim * 2 + state_dim * (2 if include_state_evol else 1)

        rng = np.random.default_rng(seed)
        self.w_in = rng.normal(0.0, np.sqrt(2.0 / in_dim), size=(hidden_dim, in_dim))
        self.b_in = np.zeros(hidden_dim, dtype=np.float64)

        scale_h = 1.0 / np.sqrt(hidden_dim)
        self.w_ih = rng.uniform(-scale_h, scale_h, size=(3 * hidden_dim, hidden_dim))
        self.b_ih = np.zeros(3 * hidden_dim, dtype=np.float64)
        self.w_hh = rng.uniform(-scale_h, scale_h, size=(3 * hidden_dim, hidden_dim))
        self.b_hh = np.zeros(3 * hidden_dim, dtype=np.float64)

        self.w_out = rng.normal(0.0, 0.05, size=(state_dim * obs_dim, hidden_dim))
        self.b_out = np.zeros(state_dim * obs_dim, dtype=np.float64)
        self.h = np.zeros(hidden_dim, dtype=np.float64)

    def reset_hidden(self) -> None:
        self.h = np.zeros(self.hidden_dim, dtype=np.float64)

    @staticmethod
    def _sigmoid(x: np.ndarray) -> np.ndarray:
        return 1.0 / (1.0 + np.exp(-np.clip(x, -60.0, 60.0)))

    def step(
        self,
        innovation: np.ndarray,
        delta_obs: np.ndarray,
        prev_dx: np.ndarray,
        prev_dx_evol: Optional[np.ndarray] = None,
    ) -> np.ndarray:
        parts = [
            np.asarray(innovation, dtype=np.float64),
            np.asarray(delta_obs, dtype=np.float64),
            np.asarray(prev_dx, dtype=np.float64),
        ]
        if self.include_state_evol:
            if prev_dx_evol is None:
                prev_dx_evol = np.zeros(self.state_dim, dtype=np.float64)
            parts.append(np.asarray(prev_dx_evol, dtype=np.float64))
        feat = np.concatenate(parts, axis=-1)

        emb = np.maximum(0.0, self.w_in @ feat + self.b_in)
        gi = self.w_ih @ emb + self.b_ih
        gh = self.w_hh @ self.h + self.b_hh
        h_dim = self.hidden_dim

        r_gate = self._sigmoid(gi[:h_dim] + gh[:h_dim])
        z_gate = self._sigmoid(gi[h_dim : 2 * h_dim] + gh[h_dim : 2 * h_dim])
        n_gate = np.tanh(gi[2 * h_dim :] + r_gate * gh[2 * h_dim :])
        self.h = (1.0 - z_gate) * n_gate + z_gate * self.h

        k_flat = self.w_out @ self.h + self.b_out
        return k_flat.reshape(self.state_dim, self.obs_dim)


if HAS_TORCH:  # pragma: no cover - active when PyTorch is installed

    class KalmanNetGainEstimator(nn.Module):
        """PyTorch GRU-based dynamic Kalman Gain estimator."""

        def __init__(
            self,
            state_dim: int = 9,
            obs_dim: int = 4,
            hidden_dim: int = 64,
            include_state_evol: bool = False,
        ):
            super().__init__()
            self.state_dim = state_dim
            self.obs_dim = obs_dim
            self.include_state_evol = include_state_evol
            in_dim = obs_dim * 2 + state_dim * (2 if include_state_evol else 1)

            self.fc_in = nn.Linear(in_dim, hidden_dim)
            self.gru = nn.GRUCell(hidden_dim, hidden_dim)
            self.fc_out = nn.Linear(hidden_dim, state_dim * obs_dim)
            self.h = None

        def reset_hidden(self, batch_size: int = 1, device: str = "cpu") -> None:
            self.h = torch.zeros(batch_size, self.gru.hidden_size, device=device)

        def forward(self, innovation, delta_obs, prev_dx, prev_dx_evol=None):
            if self.h is None:
                self.reset_hidden(innovation.size(0), innovation.device)
            parts = [innovation, delta_obs, prev_dx]
            if self.include_state_evol:
                if prev_dx_evol is None:
                    prev_dx_evol = torch.zeros_like(prev_dx)
                parts.append(prev_dx_evol)
            feat = torch.cat(parts, dim=-1)
            emb = torch.relu(self.fc_in(feat))
            self.h = self.gru(emb, self.h)
            k_flat = self.fc_out(self.h)
            return k_flat.view(-1, self.state_dim, self.obs_dim)
