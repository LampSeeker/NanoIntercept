"""Full 6-DoF closed-loop visual simulator exercising Modules 1-4 + 6-DoF rigid-body dynamics."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
import time
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np

from guidance_pipeline import (
    STANDARD_CAM_TO_BODY,
    AutonomousGuidancePipeline,
    ObstaclePillar,
    Quadrotor6DoF,
    SyntheticWorldRenderer,
)


@dataclass
class SimulationSummary:
    scenario: str
    steps_run: int
    min_target_dist: float
    min_obstacle_dist: float
    occluded_frames: int
    reacquired_after_occlusion: bool
    video_path: Optional[Path]
    backend: str = "python"
    avg_step_us: float = 0.0


def _draw_hud_frame(
    frame_bgr: np.ndarray,
    step: int,
    dist_target: float,
    min_obs_dist: float,
    out,
    drone: Quadrotor6DoF,
    self_hist: Sequence[np.ndarray],
    target_hist: Sequence[np.ndarray],
    obstacles: Sequence[ObstaclePillar],
    occluded_truth: bool,
) -> np.ndarray:
    canvas = frame_bgr.copy()
    h, w = canvas.shape[:2]

    # Draw tracked bounding box from OC-SORT
    if len(out.tracks) > 0:
        for trk in out.tracks:
            cx, cy, bw, bh, tid, score, _ = trk
            x1, y1 = int(cx - bw * 0.5), int(cy - bh * 0.5)
            x2, y2 = int(cx + bw * 0.5), int(cy + bh * 0.5)
            cv2.rectangle(canvas, (x1, y1), (x2, y2), (60, 255, 80), 2)
            cv2.putText(
                canvas,
                f"ID:{int(tid)} {score:.2f}",
                (x1, max(18, y1 - 6)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (60, 255, 80),
                2,
                cv2.LINE_AA,
            )

    # Top telemetry banner
    cv2.rectangle(canvas, (0, 0), (w, 74), (20, 24, 30), -1)
    mode_txt = "AVOID" if float(np.linalg.norm(out.a_avoid)) > 1e-3 else ("OCCLUDED" if out.target_occluded else "PURSUIT")
    mode_col = (0, 120, 255) if mode_txt == "AVOID" else ((0, 215, 255) if mode_txt == "OCCLUDED" else (80, 255, 100))
    cv2.putText(canvas, f"Step {step:03d} | MODE: {mode_txt}", (12, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.62, mode_col, 2, cv2.LINE_AA)
    cv2.putText(
        canvas,
        f"Range: {dist_target:5.2f}m | ObsMin: {min_obs_dist:5.2f}m | Vc: {out.v_closing:5.2f}m/s",
        (12, 48),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.52,
        (230, 235, 240),
        1,
        cv2.LINE_AA,
    )
    cv2.putText(
        canvas,
        f"T_des: {out.thrust_des:5.2f}N | w_des: [{out.omega_des[0]:+.2f}, {out.omega_des[1]:+.2f}, {out.omega_des[2]:+.2f}] | OccTruth:{occluded_truth}",
        (12, 67),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.46,
        (180, 200, 220),
        1,
        cv2.LINE_AA,
    )

    # Top-down radar inset (bottom-right)
    rw, rh = 170, 130
    rx0, ry0 = w - rw - 10, h - rh - 10
    cv2.rectangle(canvas, (rx0, ry0), (rx0 + rw, ry0 + rh), (18, 22, 28), -1)
    cv2.rectangle(canvas, (rx0, ry0), (rx0 + rw, ry0 + rh), (100, 115, 130), 1)

    def to_radar(p: np.ndarray) -> Tuple[int, int]:
        # Map world X [0..60], Y [-20..20] into radar box
        px = int(np.clip(rx0 + 15 + (p[0] / 60.0) * (rw - 30), rx0 + 3, rx0 + rw - 3))
        py = int(np.clip(ry0 + rh * 0.5 - (p[1] / 35.0) * (rh - 20), ry0 + 3, ry0 + rh - 3))
        return px, py

    for obs in obstacles:
        ox, oy = to_radar(np.array([obs.x, obs.y, 0.0]))
        cv2.circle(canvas, (ox, oy), max(3, int(obs.radius * 3.0)), (70, 85, 220), -1)

    for p in self_hist[-40:]:
        cv2.circle(canvas, to_radar(p), 1, (80, 255, 120), -1)
    for p in target_hist[-40:]:
        cv2.circle(canvas, to_radar(p), 1, (50, 220, 255), -1)

    cv2.circle(canvas, to_radar(drone.pos), 4, (80, 255, 120), -1)
    if len(target_hist) > 0:
        cv2.circle(canvas, to_radar(target_hist[-1]), 4, (50, 220, 255), -1)
    cv2.putText(canvas, "TOP-DOWN", (rx0 + 6, ry0 + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (190, 200, 210), 1)

    return canvas


def run_6dof_scenario(
    scenario: str = "pursuit_occlusion",
    save_video: bool = True,
    output_dir: Optional[Path] = None,
    use_kalman_net: bool = False,
    seed: int = 42,
    backend: str = "python",
) -> SimulationSummary:
    """Run a 6-DoF closed-loop visual simulation with OpenCV-rendered camera frames."""
    dt = 0.02
    max_steps = 220
    rng = np.random.default_rng(seed)

    if scenario == "pursuit_occlusion":
        drone = Quadrotor6DoF(
            mass_kg=1.2,
            pos=np.array([0.0, 0.0, 15.0]),
            vel=np.array([17.0, 0.0, 0.0]),
        )
        target_pos = np.array([42.0, -3.0, 16.5], dtype=np.float64)
        target_vel = np.array([1.0, 7.0, 0.0], dtype=np.float64)
        target_acc = np.array([0.0, 0.2, 0.0], dtype=np.float64)
        # Pole placed across the target's lateral sweep (~8-12 occluded frames) without blocking drone path
        obstacles = [ObstaclePillar(x=24.0, y=1.5, radius=0.55, z_min=0.0, z_max=35.0)]
        safe_radius = 0.0
    elif scenario == "obstacle_avoidance":
        drone = Quadrotor6DoF(
            mass_kg=1.2,
            pos=np.array([0.0, 0.0, 15.0]),
            vel=np.array([16.0, 0.0, 0.0]),
        )
        target_pos = np.array([48.0, 1.0, 15.5], dtype=np.float64)
        target_vel = np.array([2.0, 0.5, 0.0], dtype=np.float64)
        target_acc = np.array([0.0, 0.0, 0.0], dtype=np.float64)
        # Pillar directly on the initial flight path so ZEM collision avoidance must steer around it
        obstacles = [ObstaclePillar(x=22.0, y=0.3, radius=1.2, z_min=0.0, z_max=35.0)]
        safe_radius = 6.0
    else:
        raise ValueError(f"Unknown scenario '{scenario}'")

    renderer = SyntheticWorldRenderer(cam_to_body_rot=STANDARD_CAM_TO_BODY, seed=seed)
    pipeline = AutonomousGuidancePipeline(
        fx=renderer.fx,
        fy=renderer.fy,
        cx=renderer.cx,
        cy=renderer.cy,
        target_real_width=0.45,
        cam_to_body_rot=STANDARD_CAM_TO_BODY,
        nav_constant=4.5,
        max_accel=18.0,
        mass_kg=drone.mass_kg,
        attitude_kp=6.0,
        safe_radius=safe_radius,
        latency_sec=0.035,
        use_gmc=True,
        use_kalman_net=use_kalman_net,
        backend=backend,
    )

    writer = None
    video_path: Optional[Path] = None
    if save_video:
        out_dir = output_dir or (Path(__file__).resolve().parent / "output")
        out_dir.mkdir(parents=True, exist_ok=True)
        video_path = out_dir / f"sim_6dof_{scenario}.mp4"
        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
        writer = cv2.VideoWriter(str(video_path), fourcc, int(round(1.0 / dt)), (renderer.width, renderer.height))

    min_target_dist = float("inf")
    min_obs_dist = float("inf")
    occluded_frames = 0
    saw_occlusion = False
    reacquired_after_occlusion = False

    self_hist: List[np.ndarray] = []
    target_hist: List[np.ndarray] = []
    pipeline_time_sec = 0.0

    for step in range(max_steps):
        target_vel = target_vel + target_acc * dt
        target_pos = target_pos + target_vel * dt

        frame_bgr, dets, occluded_truth = renderer.render_and_detect(
            self_pos=drone.pos,
            self_rot=drone.rot,
            target_pos=target_pos,
            target_real_width=0.45,
            obstacles=obstacles,
            pixel_noise_std=0.5,
            rng=rng,
        )
        if occluded_truth:
            occluded_frames += 1
            saw_occlusion = True

        # Only feed active obstacle avoidance when safe_radius > 0
        obs_states = (
            [(obs.center_at_z(drone.pos[2]), np.zeros(3, dtype=np.float64)) for obs in obstacles]
            if safe_radius > 0.0
            else []
        )

        t_step0 = time.perf_counter()
        out = pipeline.step_from_detections(
            detections=dets,
            self_pos=drone.pos,
            self_vel=drone.vel,
            self_rot=drone.rot,
            frame_bgr=frame_bgr,
            dt=dt,
            omega_self=drone.omega_world,
            shutter_dt=-0.004,
            obstacle_states=obs_states,
            target_accel_est=target_acc,
        )
        pipeline_time_sec += time.perf_counter() - t_step0

        if saw_occlusion and not out.target_occluded and len(dets) > 0 and out.target_track_id == 1:
            reacquired_after_occlusion = True

        # Apply subtle lateral wind gust to verify closed-loop robustness
        wind = np.array([0.0, 0.4 * np.sin(step * 0.1), 0.0], dtype=np.float64)
        drone.step(thrust_des=out.thrust_des, omega_des_body=out.omega_des, dt=dt, wind_accel=wind)

        dist_target = float(np.linalg.norm(target_pos - drone.pos))
        min_target_dist = min(min_target_dist, dist_target)
        for obs in obstacles:
            d_obs = float(np.linalg.norm(drone.pos[:2] - np.array([obs.x, obs.y]))) - obs.radius
            min_obs_dist = min(min_obs_dist, d_obs)

        self_hist.append(drone.pos.copy())
        target_hist.append(target_pos.copy())

        if writer is not None:
            hud = _draw_hud_frame(
                frame_bgr, step, dist_target, min_obs_dist, out, drone, self_hist, target_hist, obstacles, occluded_truth
            )
            writer.write(hud)

        if dist_target < 1.6:
            break

    if writer is not None:
        writer.release()

    steps_run = step + 1
    return SimulationSummary(
        scenario=scenario,
        steps_run=steps_run,
        min_target_dist=min_target_dist,
        min_obstacle_dist=min_obs_dist,
        occluded_frames=occluded_frames,
        reacquired_after_occlusion=reacquired_after_occlusion,
        video_path=video_path,
        backend=backend,
        avg_step_us=(pipeline_time_sec * 1e6) / steps_run,
    )


def main() -> None:
    parser = argparse.ArgumentParser(description="Run 6-DoF closed-loop visual simulation (Modules 1-4).")
    parser.add_argument(
        "--scenario",
        choices=["pursuit_occlusion", "obstacle_avoidance", "all"],
        default="all",
    )
    parser.add_argument(
        "--backend",
        choices=["python", "cpp"],
        default="python",
        help="Select guidance pipeline core backend ('python' reference or 'cpp' AeroKit).",
    )
    parser.add_argument("--no-video", action="store_true", help="Disable MP4 video output.")
    parser.add_argument("--kalman-net", action="store_true", help="Enable KalmanNet GRU gain predictor.")
    args = parser.parse_args()

    scenarios = ["pursuit_occlusion", "obstacle_avoidance"] if args.scenario == "all" else [args.scenario]
    for sc in scenarios:
        res = run_6dof_scenario(
            scenario=sc,
            save_video=not args.no_video,
            use_kalman_net=args.kalman_net,
            backend=args.backend,
        )
        print(
            f"[{res.scenario} | {res.backend}] steps={res.steps_run} | min_target_dist={res.min_target_dist:.3f}m | "
            f"min_obs_clearance={res.min_obstacle_dist:.3f}m | occluded_frames={res.occluded_frames} | "
            f"reacquired={res.reacquired_after_occlusion} | avg_step={res.avg_step_us:.1f}us | video={res.video_path}"
        )


if __name__ == "__main__":
    main()
