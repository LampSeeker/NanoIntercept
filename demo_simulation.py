"""Closed-loop 3D pursuit + occlusion (ORU) + collision avoidance verification demo."""

from __future__ import annotations

import numpy as np

from guidance_pipeline import AutonomousGuidancePipeline


def project_world_to_pixel(
    target_pos: np.ndarray,
    self_pos: np.ndarray,
    self_rot: np.ndarray,
    cam_to_body_rot: np.ndarray,
    fx: float = 600.0,
    fy: float = 600.0,
    cx: float = 320.0,
    cy: float = 240.0,
    target_real_width: float = 0.45,
):
    """Project a 3D world point into camera pixel coordinates ``[cx, cy, w, h]``."""
    rel_world = target_pos - self_pos
    p_cam = cam_to_body_rot.T @ self_rot.T @ rel_world
    if p_cam[2] <= 0.5:
        return None
    u = fx * (p_cam[0] / p_cam[2]) + cx
    v = fy * (p_cam[1] / p_cam[2]) + cy
    w_px = fx * target_real_width / p_cam[2]
    h_px = w_px * 0.6
    if not (0.0 <= u <= 640.0 and 0.0 <= v <= 480.0):
        return None
    return np.array([u, v, w_px, h_px], dtype=np.float64)


def run_closed_loop_demo() -> None:
    dt = 0.02
    steps = 180
    # Standard optical frame (Z forward, X right, Y down) -> World FLU (X forward, Y left, Z up)
    cam_to_body = np.array(
        [
            [0.0, 0.0, 1.0],
            [-1.0, 0.0, 0.0],
            [0.0, -1.0, 0.0],
        ],
        dtype=np.float64,
    )

    pipeline = AutonomousGuidancePipeline(
        fx=600.0,
        fy=600.0,
        cx=320.0,
        cy=240.0,
        target_real_width=0.45,
        cam_to_body_rot=cam_to_body,
        nav_constant=4.5,
        max_accel=20.0,
        mass_kg=1.2,
        latency_sec=0.035,
        use_gmc=False,
    )

    self_pos = np.array([0.0, 0.0, 15.0], dtype=np.float64)
    self_vel = np.array([18.0, 0.0, 0.0], dtype=np.float64)
    self_rot = np.eye(3, dtype=np.float64)

    target_pos = np.array([40.0, 6.0, 17.5], dtype=np.float64)
    target_vel = np.array([4.0, 3.0, 0.2], dtype=np.float64)
    target_acc = np.array([0.0, 0.6, 0.0], dtype=np.float64)

    min_dist = float("inf")
    occlusion_range = range(45, 55)  # 0.2s occlusion window to verify ORU recovery

    for step in range(steps):
        target_vel = target_vel + target_acc * dt
        target_pos = target_pos + target_vel * dt

        if step in occlusion_range:
            raw_output = np.zeros((1, 6, 10), dtype=np.float64)
        else:
            box = project_world_to_pixel(target_pos, self_pos, self_rot, cam_to_body)
            raw_output = np.zeros((1, 6, 10), dtype=np.float64)
            if box is not None:
                raw_output[0, :4, 0] = box
                raw_output[0, 4, 0] = 0.92
                raw_output[0, 5, 0] = 0.01

        out = pipeline.step_from_raw_yolo(
            raw_yolo_output=raw_output,
            self_pos=self_pos,
            self_vel=self_vel,
            self_rot=self_rot,
            dt=dt,
            target_accel_est=target_acc,
        )

        # Integrate simple point-mass + attitude response for closed-loop test
        self_vel = self_vel + out.a_cmd * dt
        self_pos = self_pos + self_vel * dt
        # Align vehicle heading along velocity for camera FOV
        speed = float(np.linalg.norm(self_vel))
        if speed > 1e-3:
            x_b = self_vel / speed
            z_up = np.array([0.0, 0.0, 1.0])
            y_b = np.cross(z_up, x_b)
            y_b /= max(float(np.linalg.norm(y_b)), 1e-6)
            z_b = np.cross(x_b, y_b)
            self_rot = np.column_stack((x_b, y_b, z_b))

        dist = float(np.linalg.norm(target_pos - self_pos))
        min_dist = min(min_dist, dist)

        if step in (0, 25, 44, 50, 55, 100, 140) or dist < 1.5:
            status = "OCCLUDED" if out.target_occluded else f"ID={out.target_track_id}"
            print(
                f"[Step {step:3d}] {status:8s} | dist={dist:6.2f} m | "
                f"Vc={out.v_closing:5.2f} m/s | T_des={out.thrust_des:5.2f} N | "
                f"|a_cmd|={np.linalg.norm(out.a_cmd):5.2f} m/s^2"
            )
        if dist < 1.5:
            break

    print(f"Minimum miss distance achieved: {min_dist:.3f} m")


if __name__ == "__main__":
    run_closed_loop_demo()
