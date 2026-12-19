"""Module 4: 3D Vector PNG / APN, Range-Free LOS guidance, ZEM collision avoidance, and thrust vectoring."""

from __future__ import annotations

from typing import Optional, Sequence, Tuple

import numpy as np


def vee_map(skew_mat: np.ndarray) -> np.ndarray:
    """Extract 3D vector from a 3x3 skew-symmetric matrix (inverse of ``skew``)."""
    m = np.asarray(skew_mat, dtype=np.float64)
    return np.array([m[2, 1], m[0, 2], m[1, 0]], dtype=np.float64)


class GuidanceController3D:
    """3D Proportional Navigation (PNG/APN), Collision Avoidance, and Attitude Rate Converter."""

    def __init__(
        self,
        nav_constant: float = 4.0,
        max_accel: float = 15.0,
        mass_kg: float = 1.2,
        attitude_kp: float = 6.0,
        min_effective_range: float = 3.0,
        min_vertical_accel: float = -6.0,
    ):
        self.N = float(nav_constant)
        self.a_max = float(max_accel)
        self.mass = float(mass_kg)
        self.k_R = float(attitude_kp)
        self.min_effective_range = float(min_effective_range)
        self.min_vertical_accel = float(min_vertical_accel)
        self.gravity = np.array([0.0, 0.0, -9.81], dtype=np.float64)

    def _clip_accel(self, a_cmd: np.ndarray) -> np.ndarray:
        accel_norm = float(np.linalg.norm(a_cmd))
        if accel_norm > self.a_max and accel_norm > 1e-9:
            return (a_cmd / accel_norm) * self.a_max
        return a_cmd

    def compute_pursuit_accel(
        self,
        self_pos: Sequence[float],
        self_vel: Sequence[float],
        target_pos: Sequence[float],
        target_vel: Sequence[float],
        target_accel: Optional[Sequence[float]] = None,
        mode: str = "vector_png",
    ) -> Tuple[np.ndarray, np.ndarray, float]:
        """Compute 3D PNG / APN lateral acceleration command ``(a_cmd, omega_los, v_closing)``."""
        p_self = np.asarray(self_pos, dtype=np.float64)
        v_self = np.asarray(self_vel, dtype=np.float64)
        p_tgt = np.asarray(target_pos, dtype=np.float64)
        v_tgt = np.asarray(target_vel, dtype=np.float64)

        r_vec = p_tgt - p_self
        dist = max(float(np.linalg.norm(r_vec)), 1e-3)
        u_r = r_vec / dist

        v_rel = v_tgt - v_self
        v_closing = -float(np.dot(v_rel, u_r))
        omega_los = np.cross(r_vec, v_rel) / (dist ** 2)

        # Terminal 1/R^2 singularity guard: hold collision course inside min_effective_range
        eff_dist = max(dist, self.min_effective_range)
        omega_los_cmd = np.cross(r_vec, v_rel) / (eff_dist ** 2)
        terminal_taper = min(1.0, dist / max(self.min_effective_range, 1e-3))

        if mode == "tpng":
            u_ref = u_r
        elif mode == "vector_png":
            self_speed = float(np.linalg.norm(v_self))
            u_ref = v_self / self_speed if self_speed > 0.5 else u_r
        else:
            raise ValueError(f"Unsupported guidance mode '{mode}', expected 'vector_png' or 'tpng'")

        a_cmd = self.N * max(v_closing, 1.0) * np.cross(omega_los_cmd, u_ref) * terminal_taper

        if target_accel is not None:
            a_t = np.asarray(target_accel, dtype=np.float64)
            a_target_perp = a_t - float(np.dot(a_t, u_r)) * u_r
            a_cmd = a_cmd + 0.5 * self.N * a_target_perp * terminal_taper

        a_cmd = self._clip_accel(a_cmd)
        return a_cmd, omega_los, v_closing

    @staticmethod
    def compute_range_free_los_rate(
        bearing_world: Sequence[float],
        apparent_bearing_rate_world: Sequence[float],
        omega_self_world: Optional[Sequence[float]] = None,
    ) -> np.ndarray:
        """Reconstruct inertial 3D LOS angular velocity ``Omega_LOS`` from vision + IMU gyro.

        Args:
            bearing_world: Unit LOS vector ``b_w`` in world frame.
            apparent_bearing_rate_world: Camera-frame bearing rate rotated into world frame
                ``R_self * b_dot_cam``.
            omega_self_world: Vehicle angular velocity ``omega_self`` in world frame.
        """
        b_w = np.asarray(bearing_world, dtype=np.float64)
        b_w = b_w / max(float(np.linalg.norm(b_w)), 1e-9)
        b_dot_app = np.asarray(apparent_bearing_rate_world, dtype=np.float64)
        if omega_self_world is not None:
            omega = np.asarray(omega_self_world, dtype=np.float64)
            b_dot_inertial = b_dot_app + np.cross(omega, b_w)
        else:
            b_dot_inertial = b_dot_app
        return np.cross(b_w, b_dot_inertial)

    def compute_range_free_pursuit_accel(
        self,
        bearing_world: Sequence[float],
        apparent_bearing_rate_world: Sequence[float],
        omega_self_world: Optional[Sequence[float]],
        self_vel: Sequence[float],
        assumed_closing_speed: float = 30.0,
    ) -> Tuple[np.ndarray, np.ndarray]:
        """Compute Range-Free PNG command using vision bearing rate and assumed closing speed."""
        b_w = np.asarray(bearing_world, dtype=np.float64)
        b_w = b_w / max(float(np.linalg.norm(b_w)), 1e-9)
        omega_los = self.compute_range_free_los_rate(b_w, apparent_bearing_rate_world, omega_self_world)

        v_self = np.asarray(self_vel, dtype=np.float64)
        speed = float(np.linalg.norm(v_self))
        u_m = v_self / speed if speed > 0.5 else b_w

        k_nav = self.N * float(assumed_closing_speed)
        a_cmd = self._clip_accel(k_nav * np.cross(omega_los, u_m))
        return a_cmd, omega_los

    def compute_collision_avoidance_accel(
        self,
        self_pos: Sequence[float],
        self_vel: Sequence[float],
        obs_pos: Sequence[float],
        obs_vel: Sequence[float],
        safe_radius: float = 3.0,
    ) -> np.ndarray:
        """Compute ZEM / Time-to-Go collision avoidance lateral acceleration."""
        p_self = np.asarray(self_pos, dtype=np.float64)
        v_self = np.asarray(self_vel, dtype=np.float64)
        p_obs = np.asarray(obs_pos, dtype=np.float64)
        v_obs = np.asarray(obs_vel, dtype=np.float64)

        r_vec = p_obs - p_self
        dist = max(float(np.linalg.norm(r_vec)), 1e-3)
        u_r = r_vec / dist

        v_rel = v_obs - v_self
        v_closing = -float(np.dot(v_rel, u_r))
        if v_closing <= 0.1:
            return np.zeros(3, dtype=np.float64)

        t_go = dist / v_closing
        zem = r_vec + v_rel * t_go
        zem_dist = float(np.linalg.norm(zem))

        if zem_dist >= safe_radius:
            return np.zeros(3, dtype=np.float64)

        if zem_dist < 1e-3:
            u_avoid = np.cross(u_r, np.array([0.0, 0.0, 1.0], dtype=np.float64))
            norm_u = float(np.linalg.norm(u_avoid))
            if norm_u < 1e-3:
                u_avoid = np.cross(u_r, np.array([1.0, 0.0, 0.0], dtype=np.float64))
                norm_u = float(np.linalg.norm(u_avoid))
            u_avoid /= max(norm_u, 1e-3)
        else:
            # zem = (obs_future - self_future) points toward obstacle; self repels along -zem
            u_avoid = -(zem / zem_dist)

        a_avoid = (2.0 * (safe_radius - zem_dist) / max(t_go ** 2, 0.05)) * u_avoid
        return self._clip_accel(a_avoid)

    def accel_to_attitude_rates(
        self,
        a_cmd: Sequence[float],
        self_rot_world: np.ndarray,
        target_los_vec: Sequence[float],
    ) -> Tuple[float, np.ndarray, np.ndarray]:
        """Convert acceleration command to ``(thrust_des, omega_des, R_des)`` via SO(3) attitude control."""
        a = np.asarray(a_cmd, dtype=np.float64).copy()
        # Prevent quadrotor negative-G inversion (keep net upward thrust > 0)
        a[2] = max(a[2], self.min_vertical_accel)
        r_self = np.asarray(self_rot_world, dtype=np.float64)
        los = np.asarray(target_los_vec, dtype=np.float64)

        f_des = self.mass * (a - self.gravity)
        thrust_des = float(np.linalg.norm(f_des))
        z_b_des = f_des / max(thrust_des, 1e-5)

        heading_vec = np.array([los[0], los[1], 0.0], dtype=np.float64)
        if float(np.linalg.norm(heading_vec)) < 1e-3:
            heading_vec = r_self[:, 0]
        x_c_des = heading_vec / max(float(np.linalg.norm(heading_vec)), 1e-9)

        y_b_des = np.cross(z_b_des, x_c_des)
        y_norm = float(np.linalg.norm(y_b_des))
        if y_norm < 1e-5:
            x_c_des = np.array([1.0, 0.0, 0.0], dtype=np.float64) if abs(z_b_des[0]) < 0.9 else np.array([0.0, 1.0, 0.0], dtype=np.float64)
            y_b_des = np.cross(z_b_des, x_c_des)
            y_norm = float(np.linalg.norm(y_b_des))
        y_b_des /= max(y_norm, 1e-5)
        x_b_des = np.cross(y_b_des, z_b_des)

        r_des = np.column_stack((x_b_des, y_b_des, z_b_des))
        err_mat = 0.5 * (r_des.T @ r_self - r_self.T @ r_des)
        e_r = vee_map(err_mat)
        omega_des = -self.k_R * e_r
        return thrust_des, omega_des, r_des
