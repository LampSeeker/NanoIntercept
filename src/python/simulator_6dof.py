"""6-DoF quadrotor dynamics, inner-loop rate controller, and 3D OpenCV synthetic camera renderer."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from typing import Deque, List, Optional, Sequence, Tuple

import cv2
import numpy as np

from .module3_inekf_kalmannet import _so3_exp_and_left_jacobian


STANDARD_CAM_TO_BODY = np.array(
    [
        [0.0, 0.0, 1.0],
        [-1.0, 0.0, 0.0],
        [0.0, -1.0, 0.0],
    ],
    dtype=np.float64,
)


@dataclass
class ObstaclePillar:
    """Vertical cylindrical obstacle in 3D world coordinates for occlusion & avoidance tests."""

    x: float
    y: float
    radius: float
    z_min: float = 0.0
    z_max: float = 40.0
    color_bgr: Tuple[int, int, int] = (70, 85, 165)

    def center_at_z(self, z: float) -> np.ndarray:
        return np.array([self.x, self.y, float(np.clip(z, self.z_min, self.z_max))], dtype=np.float64)


@dataclass
class Quadrotor6DoF:
    """6-DoF rigid-body quadrotor with inner-loop thrust and body-rate tracking (Module 5 proxy)."""

    mass_kg: float = 1.2
    gravity: float = 9.81
    drag_coeff: float = 0.004
    tau_thrust: float = 0.02
    tau_omega: float = 0.03
    max_thrust: float = 45.0
    min_thrust: float = 0.5
    max_rate: float = 8.0

    pos: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 15.0], dtype=np.float64))
    vel: np.ndarray = field(default_factory=lambda: np.array([15.0, 0.0, 0.0], dtype=np.float64))
    rot: np.ndarray = field(default_factory=lambda: np.eye(3, dtype=np.float64))
    omega_body: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    thrust_actual: float = field(init=False)

    def __post_init__(self) -> None:
        self.pos = np.asarray(self.pos, dtype=np.float64).copy()
        self.vel = np.asarray(self.vel, dtype=np.float64).copy()
        self.rot = np.asarray(self.rot, dtype=np.float64).copy()
        self.omega_body = np.asarray(self.omega_body, dtype=np.float64).copy()
        self.thrust_actual = self.mass_kg * self.gravity

    @property
    def omega_world(self) -> np.ndarray:
        return self.rot @ self.omega_body

    def step(
        self,
        thrust_des: float,
        omega_des_body: Sequence[float],
        dt: float,
        wind_accel: Optional[Sequence[float]] = None,
    ) -> None:
        """Advance 6-DoF state by ``dt`` seconds under desired thrust and body angular rate."""
        t_cmd = float(np.clip(thrust_des, self.min_thrust, self.max_thrust))
        alpha_t = min(1.0, dt / max(self.tau_thrust, 1e-4))
        self.thrust_actual += alpha_t * (t_cmd - self.thrust_actual)

        w_cmd = np.clip(np.asarray(omega_des_body, dtype=np.float64), -self.max_rate, self.max_rate)
        alpha_w = min(1.0, dt / max(self.tau_omega, 1e-4))
        self.omega_body = self.omega_body + alpha_w * (w_cmd - self.omega_body)

        delta_rot, _ = _so3_exp_and_left_jacobian(self.omega_body * dt)
        self.rot = self.rot @ delta_rot
        # Re-orthonormalize via SVD only against long-horizon float drift
        u_svd, _, vt_svd = np.linalg.svd(self.rot)
        self.rot = u_svd @ vt_svd

        thrust_world = (self.thrust_actual / self.mass_kg) * self.rot[:, 2]
        speed = float(np.linalg.norm(self.vel))
        drag_acc = -(self.drag_coeff / self.mass_kg) * speed * self.vel
        grav_acc = np.array([0.0, 0.0, -self.gravity], dtype=np.float64)
        wind = np.zeros(3, dtype=np.float64) if wind_accel is None else np.asarray(wind_accel, dtype=np.float64)

        total_acc = thrust_world + grav_acc + drag_acc + wind
        self.vel = self.vel + total_acc * dt
        self.pos = self.pos + self.vel * dt


class SyntheticWorldRenderer:
    """Renders 3D textured ground landmarks, obstacles, and moving target into 640x480 BGR frames."""

    def __init__(
        self,
        width: int = 640,
        height: int = 480,
        fx: float = 600.0,
        fy: float = 600.0,
        cx: float = 320.0,
        cy: float = 240.0,
        cam_to_body_rot: Optional[np.ndarray] = None,
        seed: int = 123,
    ):
        self.width = width
        self.height = height
        self.fx = fx
        self.fy = fy
        self.cx = cx
        self.cy = cy
        self.R_c_b = STANDARD_CAM_TO_BODY if cam_to_body_rot is None else np.asarray(cam_to_body_rot, dtype=np.float64)

        rng = np.random.default_rng(seed)
        # Ground & mid-air textured landmarks so MaskedGMC optical flow tracks camera motion accurately
        xs = rng.uniform(-30.0, 120.0, size=180)
        ys = rng.uniform(-60.0, 60.0, size=180)
        zs = rng.choice([0.0, 0.0, 0.0, 2.0, 5.0], size=180)
        self.landmarks = np.column_stack([xs, ys, zs])
        self.landmark_colors = [
            tuple(int(c) for c in rng.integers(55, 195, size=3)) for _ in range(len(self.landmarks))
        ]

    def world_to_camera(self, point_world: np.ndarray, self_pos: np.ndarray, self_rot: np.ndarray) -> np.ndarray:
        return self.R_c_b.T @ self_rot.T @ (point_world - self_pos)

    def project_point(
        self, point_world: np.ndarray, self_pos: np.ndarray, self_rot: np.ndarray
    ) -> Optional[Tuple[float, float, float]]:
        p_cam = self.world_to_camera(point_world, self_pos, self_rot)
        if p_cam[2] <= 0.4:
            return None
        u = self.fx * (p_cam[0] / p_cam[2]) + self.cx
        v = self.fy * (p_cam[1] / p_cam[2]) + self.cy
        return float(u), float(v), float(p_cam[2])

    @staticmethod
    def is_occluded_by_pillar(
        self_pos: np.ndarray, target_pos: np.ndarray, pillar: ObstaclePillar
    ) -> bool:
        """Check whether the 2D line segment from ``self_pos`` to ``target_pos`` intersects ``pillar``."""
        p0 = self_pos[:2]
        p1 = target_pos[:2]
        c = np.array([pillar.x, pillar.y], dtype=np.float64)
        d = p1 - p0
        denom = float(np.dot(d, d))
        if denom < 1e-9:
            return False
        t = float(np.clip(np.dot(c - p0, d) / denom, 0.0, 1.0))
        if t <= 0.02 or t >= 0.98:
            return False
        closest = p0 + t * d
        dist_xy = float(np.linalg.norm(closest - c))
        if dist_xy > pillar.radius:
            return False
        z_at_t = float(self_pos[2] + t * (target_pos[2] - self_pos[2]))
        return pillar.z_min <= z_at_t <= pillar.z_max

    def render_and_detect(
        self,
        self_pos: np.ndarray,
        self_rot: np.ndarray,
        target_pos: np.ndarray,
        target_real_width: float = 0.45,
        obstacles: Optional[Sequence[ObstaclePillar]] = None,
        pixel_noise_std: float = 0.6,
        rng: Optional[np.random.Generator] = None,
    ) -> Tuple[np.ndarray, np.ndarray, bool]:
        """Render BGR camera image and synthesize ``[cx, cy, w, h, score, class_id]`` detections."""
        # True 3D attitude-projected sky vs ground mask via world-UP normal in camera frame
        up_cam = self.R_c_b.T @ self_rot.T @ np.array([0.0, 0.0, 1.0], dtype=np.float64)
        a_u = up_cam[0] / self.fx
        b_v = up_cam[1] / self.fy
        c_0 = up_cam[2] - a_u * self.cx - b_v * self.cy
        vv, uu = np.ogrid[: self.height, : self.width]
        sky_mask = (a_u * uu + b_v * vv + c_0) > 0.0

        frame = np.empty((self.height, self.width, 3), dtype=np.uint8)
        frame[sky_mask] = (205, 170, 125)
        frame[~sky_mask] = (68, 92, 65)

        # Draw perspective ground grid lines on z=0 plane
        for gx in range(-20, 101, 10):
            p1 = self.project_point(np.array([float(gx), -50.0, 0.0]), self_pos, self_rot)
            p2 = self.project_point(np.array([float(gx), 50.0, 0.0]), self_pos, self_rot)
            if p1 is not None and p2 is not None:
                cv2.line(frame, (int(p1[0]), int(p1[1])), (int(p2[0]), int(p2[1])), (86, 114, 82), 1)
        for gy in range(-50, 51, 10):
            p1 = self.project_point(np.array([-20.0, float(gy), 0.0]), self_pos, self_rot)
            p2 = self.project_point(np.array([100.0, float(gy), 0.0]), self_pos, self_rot)
            if p1 is not None and p2 is not None:
                cv2.line(frame, (int(p1[0]), int(p1[1])), (int(p2[0]), int(p2[1])), (86, 114, 82), 1)

        # Draw textured background landmarks for optical flow / GMC
        for lm, color in zip(self.landmarks, self.landmark_colors):
            proj = self.project_point(lm, self_pos, self_rot)
            if proj is None:
                continue
            u, v, z = proj
            if -30 <= u <= self.width + 30 and -30 <= v <= self.height + 30:
                size = max(2, min(18, int(120.0 / max(z, 1.0))))
                cv2.rectangle(frame, (int(u - size), int(v - size)), (int(u + size), int(v + size)), color, -1)

        # Depth-sort target and obstacles so occluding pillars render over the target
        draw_items: List[Tuple[float, str, object]] = []
        tgt_proj = self.project_point(target_pos, self_pos, self_rot)
        occluded = False
        if tgt_proj is not None:
            draw_items.append((tgt_proj[2], "target", tgt_proj))

        if obstacles:
            for obs in obstacles:
                if self.is_occluded_by_pillar(self_pos, target_pos, obs):
                    occluded = True
                c_pt = obs.center_at_z(self_pos[2])
                obs_proj = self.project_point(c_pt, self_pos, self_rot)
                if obs_proj is not None:
                    draw_items.append((obs_proj[2], "pillar", (obs, obs_proj)))

        # Painter's algorithm (far to near)
        draw_items.sort(key=lambda item: item[0], reverse=True)
        detections = np.empty((0, 6), dtype=np.float64)

        for _, kind, payload in draw_items:
            if kind == "pillar":
                obs, obs_proj = payload  # type: ignore[misc]
                u_o, v_o, z_o = obs_proj
                half_w = max(4, int(self.fx * obs.radius / max(z_o, 0.5)))
                top_proj = self.project_point(np.array([obs.x, obs.y, obs.z_max]), self_pos, self_rot)
                bot_proj = self.project_point(np.array([obs.x, obs.y, obs.z_min]), self_pos, self_rot)
                y_top = int(top_proj[1]) if top_proj is not None else 0
                y_bot = int(bot_proj[1]) if bot_proj is not None else self.height - 1
                x1, x2 = max(0, int(u_o - half_w)), min(self.width - 1, int(u_o + half_w))
                y1, y2 = max(0, min(y_top, y_bot)), min(self.height - 1, max(y_top, y_bot))
                if x2 > x1 and y2 > y1:
                    cv2.rectangle(frame, (x1, y1), (x2, y2), obs.color_bgr, -1)
                    cv2.rectangle(frame, (x1, y1), (x2, y2), (30, 30, 50), 2)
            elif kind == "target":
                u_t, v_t, z_t = payload  # type: ignore[misc]
                w_px = self.fx * target_real_width / max(z_t, 0.5)
                h_px = w_px * 0.65
                if 0.0 <= u_t <= self.width and 0.0 <= v_t <= self.height:
                    rad_x = max(3, int(w_px * 0.5))
                    rad_y = max(2, int(h_px * 0.5))
                    cv2.ellipse(frame, (int(u_t), int(v_t)), (rad_x, rad_y), 0, 0, 360, (30, 220, 255), -1)
                    cv2.ellipse(frame, (int(u_t), int(v_t)), (rad_x, rad_y), 0, 0, 360, (0, 80, 200), 2)
                    if not occluded:
                        nu = float(rng.normal(0.0, pixel_noise_std)) if rng is not None else 0.0
                        nv = float(rng.normal(0.0, pixel_noise_std)) if rng is not None else 0.0
                        nw = float(rng.normal(0.0, pixel_noise_std * 0.5)) if rng is not None else 0.0
                        detections = np.array(
                            [[u_t + nu, v_t + nv, max(2.0, w_px + nw), max(2.0, h_px), 0.94, 0.0]],
                            dtype=np.float64,
                        )

        return frame, detections, occluded


class SensorLatencyBuffer:
    """Delays vision detections by ``latency_steps`` frames to test latency & shutter-IMU compensation."""

    def __init__(self, latency_steps: int = 2):
        self.latency_steps = max(0, int(latency_steps))
        self.queue: Deque[Tuple[np.ndarray, np.ndarray]] = deque()

    def push_and_pop(self, frame_bgr: np.ndarray, detections: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        self.queue.append((frame_bgr, detections))
        if len(self.queue) > self.latency_steps:
            return self.queue.popleft()
        return frame_bgr, np.empty((0, 6), dtype=np.float64)
