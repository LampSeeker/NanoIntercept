"""Interactive 3D simulation backend server powering the Three.js flight visualizer."""

from __future__ import annotations

import argparse
import json
import mimetypes
import threading
import webbrowser
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Dict, List, Optional
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np

from guidance_pipeline import (
    STANDARD_CAM_TO_BODY,
    AutonomousGuidancePipeline,
    ObstaclePillar,
    Quadrotor6DoF,
    SyntheticWorldRenderer,
)

ROOT = Path(__file__).resolve().parent
WEB_DIR = ROOT / "web"
THREE_DIR = ROOT.parent / "spear-spatial-rag" / "node_modules" / "three"


def _rot_to_euler_deg(rot: np.ndarray) -> tuple[float, float, float]:
    """Extract ZYX Euler angles (roll, pitch, yaw) in degrees from an SO(3) matrix."""
    sy = float(-np.clip(rot[2, 0], -1.0, 1.0))
    pitch = float(np.arcsin(sy))
    if abs(np.cos(pitch)) > 1e-6:
        roll = float(np.arctan2(rot[2, 1], rot[2, 2]))
        yaw = float(np.arctan2(rot[1, 0], rot[0, 0]))
    else:
        roll = 0.0
        yaw = float(np.arctan2(-rot[0, 1], rot[1, 1]))
    return float(np.rad2deg(roll)), float(np.rad2deg(pitch)), float(np.rad2deg(yaw))


def get_scenario_defaults(scenario: str) -> Dict[str, Any]:
    if scenario == "pursuit_occlusion":
        return {
            "scenario": "pursuit_occlusion",
            "self_pos": [0.0, 0.0, 15.0],
            "self_vel": [17.0, 0.0, 0.0],
            "target_pos": [42.0, -3.0, 16.5],
            "target_vel": [1.0, 7.0, 0.0],
            "target_acc": [0.0, 0.2, 0.0],
            "maneuver_freq": 0.0,
            "maneuver_amp_z": 0.0,
            "obstacles": [{"x": 24.0, "y": 1.5, "radius": 0.55, "z_min": 0.0, "z_max": 35.0}],
            "safe_radius": 0.0,
            "nav_constant": 4.5,
            "max_accel": 18.0,
            "latency_sec": 0.035,
            "wind_amp": 0.4,
            "use_gmc": True,
            "use_kalman_net": False,
            "max_steps": 200,
        }
    if scenario == "obstacle_avoidance":
        return {
            "scenario": "obstacle_avoidance",
            "self_pos": [0.0, 0.0, 15.0],
            "self_vel": [16.0, 0.0, 0.0],
            "target_pos": [48.0, 1.0, 15.5],
            "target_vel": [2.0, 0.5, 0.0],
            "target_acc": [0.0, 0.0, 0.0],
            "maneuver_freq": 0.0,
            "maneuver_amp_z": 0.0,
            "obstacles": [{"x": 25.0, "y": 0.3, "radius": 1.2, "z_min": 0.0, "z_max": 35.0}],
            "safe_radius": 6.5,
            "nav_constant": 4.5,
            "max_accel": 18.0,
            "latency_sec": 0.035,
            "wind_amp": 0.3,
            "use_gmc": True,
            "use_kalman_net": False,
            "max_steps": 220,
        }
    # Default: 3D maneuvering target pursuit
    return {
        "scenario": "maneuvering_3d",
        "self_pos": [0.0, 0.0, 14.0],
        "self_vel": [17.0, 0.0, 0.0],
        "target_pos": [44.0, -4.0, 18.0],
        "target_vel": [2.5, 5.5, 2.0],
        "target_acc": [0.0, -1.2, -1.5],
        "maneuver_freq": 1.4,
        "maneuver_amp_z": 3.5,
        "obstacles": [
            {"x": 20.0, "y": -5.5, "radius": 1.1, "z_min": 0.0, "z_max": 35.0},
            {"x": 30.0, "y": 6.5, "radius": 1.3, "z_min": 0.0, "z_max": 35.0},
        ],
        "safe_radius": 4.0,
        "nav_constant": 4.5,
        "max_accel": 19.0,
        "latency_sec": 0.035,
        "wind_amp": 0.5,
        "use_gmc": True,
        "use_kalman_net": False,
        "max_steps": 220,
    }


class SimulationStore:
    """Thread-safe cache of the latest simulated episode and JPEG camera frames."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._frames_jpeg: List[bytes] = []
        self._last_result: Optional[Dict[str, Any]] = None

    def set_episode(self, result: Dict[str, Any], frames_jpeg: List[bytes]) -> None:
        with self._lock:
            self._last_result = result
            self._frames_jpeg = frames_jpeg

    def get_frame_jpeg(self, step_idx: int) -> Optional[bytes]:
        with self._lock:
            if 0 <= step_idx < len(self._frames_jpeg):
                return self._frames_jpeg[step_idx]
            return None


def simulate_episode(config: Optional[Dict[str, Any]] = None, render_cam: bool = True) -> tuple[Dict[str, Any], List[bytes]]:
    """Execute full 6-DoF + Modules 1-4 simulation and return JSON-serializable telemetry + JPEG frames."""
    cfg_in = config or {}
    scenario = str(cfg_in.get("scenario", "maneuvering_3d"))
    params = get_scenario_defaults(scenario)
    for k, v in cfg_in.items():
        if v is not None:
            params[k] = v

    dt = 0.02
    max_steps = int(np.clip(int(params["max_steps"]), 20, 400))
    rng = np.random.default_rng(42)

    drone = Quadrotor6DoF(
        mass_kg=1.2,
        pos=np.asarray(params["self_pos"], dtype=np.float64),
        vel=np.asarray(params["self_vel"], dtype=np.float64),
    )
    target_pos = np.asarray(params["target_pos"], dtype=np.float64).copy()
    target_vel = np.asarray(params["target_vel"], dtype=np.float64).copy()
    base_acc = np.asarray(params["target_acc"], dtype=np.float64).copy()
    maneuver_freq = float(params.get("maneuver_freq", 0.0))
    maneuver_amp_z = float(params.get("maneuver_amp_z", 0.0))

    obstacles = [
        ObstaclePillar(
            x=float(o["x"]),
            y=float(o["y"]),
            radius=float(o.get("radius", 1.0)),
            z_min=float(o.get("z_min", 0.0)),
            z_max=float(o.get("z_max", 35.0)),
        )
        for o in params.get("obstacles", [])
    ]

    safe_radius = float(params["safe_radius"])
    wind_amp = float(params["wind_amp"])
    fov_fx = float(params.get("fov_fx", 450.0))

    renderer = SyntheticWorldRenderer(fx=fov_fx, fy=fov_fx, cam_to_body_rot=STANDARD_CAM_TO_BODY, seed=42)
    pipeline = AutonomousGuidancePipeline(
        fx=renderer.fx,
        fy=renderer.fy,
        cx=renderer.cx,
        cy=renderer.cy,
        target_real_width=0.45,
        cam_to_body_rot=STANDARD_CAM_TO_BODY,
        nav_constant=float(params["nav_constant"]),
        max_accel=float(params["max_accel"]),
        mass_kg=drone.mass_kg,
        attitude_kp=6.0,
        safe_radius=safe_radius,
        latency_sec=float(params["latency_sec"]),
        use_gmc=bool(params.get("use_gmc", True)),
        use_kalman_net=bool(params.get("use_kalman_net", False)),
    )

    frames_out: List[Dict[str, Any]] = []
    frames_jpeg: List[bytes] = []
    events: List[Dict[str, Any]] = []

    min_target_dist = float("inf")
    min_obs_dist = float("inf")
    occluded_frames = 0
    saw_occlusion = False
    reacquired_after_occlusion = False

    prev_occluded = False
    prev_avoiding = False
    prev_saturated = False
    prev_terminal = False
    occ_start_step = 0
    pos_err_sq: List[float] = []
    vel_err_sq: List[float] = []
    peak_accel = 0.0
    peak_thrust = 0.0
    peak_tilt_deg = 0.0
    saturated_steps = 0

    for step in range(max_steps):
        t = step * dt
        cur_acc = base_acc.copy()
        if maneuver_freq > 0.0:
            cur_acc[1] += maneuver_amp_z * 0.7 * np.cos(maneuver_freq * t)
            cur_acc[2] += maneuver_amp_z * np.sin(maneuver_freq * t)

        target_vel = target_vel + cur_acc * dt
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

        obs_states = (
            [(obs.center_at_z(drone.pos[2]), np.zeros(3, dtype=np.float64)) for obs in obstacles]
            if safe_radius > 0.0
            else []
        )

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
            target_accel_est=cur_acc,
        )

        if saw_occlusion and not out.target_occluded and len(dets) > 0 and out.target_track_id == 1:
            reacquired_after_occlusion = True

        if render_cam:
            cam_vis = cv2.resize(frame_bgr, (320, 240))
            sx, sy = 320.0 / renderer.width, 240.0 / renderer.height
            for trk in out.tracks:
                cx, cy, bw, bh, tid, score, _ = trk
                x1, y1 = int((cx - bw * 0.5) * sx), int((cy - bh * 0.5) * sy)
                x2, y2 = int((cx + bw * 0.5) * sx), int((cy + bh * 0.5) * sy)
                cv2.rectangle(cam_vis, (x1, y1), (x2, y2), (60, 255, 100), 2)
                cv2.putText(cam_vis, f"ID:{int(tid)}", (x1, max(14, y1 - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (60, 255, 100), 1)
            if out.target_occluded:
                cv2.putText(cam_vis, "OCCLUDED (ORU + InEKF)", (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 215, 255), 2)
            elif float(np.linalg.norm(out.a_avoid)) > 1e-3:
                cv2.putText(cam_vis, "ZEM AVOIDANCE", (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (60, 120, 255), 2)
            ok, buf = cv2.imencode(".jpg", cam_vis, [int(cv2.IMWRITE_JPEG_QUALITY), 78])
            if ok:
                frames_jpeg.append(buf.tobytes())

        dist_target = float(np.linalg.norm(target_pos - drone.pos))
        min_target_dist = min(min_target_dist, dist_target)
        step_obs_clear = float("inf")
        for obs in obstacles:
            d_obs = float(np.linalg.norm(drone.pos[:2] - np.array([obs.x, obs.y]))) - obs.radius
            step_obs_clear = min(step_obs_clear, d_obs)
            min_obs_dist = min(min_obs_dist, d_obs)

        inekf_err = (
            float(np.linalg.norm(out.target_future_pos - target_pos))
            if out.target_future_pos is not None
            else None
        )
        inekf_vel_err = (
            float(np.linalg.norm(out.target_vel - target_vel))
            if out.target_vel is not None
            else None
        )
        if inekf_err is not None and step >= 5:
            pos_err_sq.append(inekf_err ** 2)
        if inekf_vel_err is not None and step >= 5:
            vel_err_sq.append(inekf_vel_err ** 2)

        a_cmd_norm = float(np.linalg.norm(out.a_cmd))
        a_pursuit_norm = float(np.linalg.norm(out.a_pursuit))
        a_avoid_norm = float(np.linalg.norm(out.a_avoid))
        roll_deg, pitch_deg, yaw_deg = _rot_to_euler_deg(drone.rot)
        tilt_deg = float(np.rad2deg(np.arccos(np.clip(drone.rot[2, 2], -1.0, 1.0))))

        peak_accel = max(peak_accel, a_cmd_norm)
        peak_thrust = max(peak_thrust, float(out.thrust_des))
        peak_tilt_deg = max(peak_tilt_deg, tilt_deg)
        is_saturated = a_cmd_norm >= 0.98 * float(params["max_accel"])
        if is_saturated:
            saturated_steps += 1

        # Structured engineering event log
        if step == 0:
            events.append({
                "step": step,
                "t": round(t, 2),
                "level": "INFO",
                "code": "INIT",
                "message": f"Target locked ID={out.target_track_id}, initial range={dist_target:.2f}m, N={params['nav_constant']}",
            })

        if out.target_occluded and not prev_occluded:
            occ_start_step = step
            events.append({
                "step": step,
                "t": round(t, 2),
                "level": "WARN",
                "code": "OCCLUSION_START",
                "message": f"Target lost/occluded at range={dist_target:.2f}m; coasting on InEKF prediction",
            })
        elif not out.target_occluded and prev_occluded:
            gap = step - occ_start_step
            events.append({
                "step": step,
                "t": round(t, 2),
                "level": "OK",
                "code": "ORU_RECOVERY",
                "message": f"Re-acquired ID={out.target_track_id} after {gap} frames ({gap*dt:.2f}s); ORU trajectory re-updated",
            })
        prev_occluded = bool(out.target_occluded)

        is_avoiding = a_avoid_norm > 1e-3
        if is_avoiding and not prev_avoiding:
            events.append({
                "step": step,
                "t": round(t, 2),
                "level": "WARN",
                "code": "ZEM_AVOID_ENTER",
                "message": f"ZEM < R_safe ({safe_radius:.1f}m); obstacle avoidance active (clearance={step_obs_clear:.2f}m)",
            })
        elif not is_avoiding and prev_avoiding:
            events.append({
                "step": step,
                "t": round(t, 2),
                "level": "OK",
                "code": "ZEM_AVOID_EXIT",
                "message": f"Obstacle corridor cleared (clearance={step_obs_clear:.2f}m); resuming pursuit",
            })
        prev_avoiding = is_avoiding

        if is_saturated and not prev_saturated:
            events.append({
                "step": step,
                "t": round(t, 2),
                "level": "WARN",
                "code": "ACCEL_SAT",
                "message": f"|a_cmd| saturated at {a_cmd_norm:.2f} m/s^2",
            })
        prev_saturated = is_saturated

        is_terminal = dist_target < 3.0
        if is_terminal and not prev_terminal:
            events.append({
                "step": step,
                "t": round(t, 2),
                "level": "INFO",
                "code": "TERMINAL_PHASE",
                "message": f"Entered terminal taper zone (R={dist_target:.2f}m < 3.0m), holding collision course",
            })
        prev_terminal = is_terminal

        frames_out.append(
            {
                "step": step,
                "t": round(t, 4),
                "self_pos": [round(float(x), 4) for x in drone.pos],
                "self_vel": [round(float(x), 4) for x in drone.vel],
                "self_speed": round(float(np.linalg.norm(drone.vel)), 4),
                "self_rot": [[round(float(v), 5) for v in row] for row in drone.rot],
                "roll_deg": round(roll_deg, 2),
                "pitch_deg": round(pitch_deg, 2),
                "yaw_deg": round(yaw_deg, 2),
                "tilt_deg": round(tilt_deg, 2),
                "omega_body": [round(float(x), 4) for x in drone.omega_body],
                "target_pos": [round(float(x), 4) for x in target_pos],
                "target_vel": [round(float(x), 4) for x in target_vel],
                "inekf_pos": (
                    [round(float(x), 4) for x in out.target_future_pos]
                    if out.target_future_pos is not None
                    else None
                ),
                "a_cmd": [round(float(x), 4) for x in out.a_cmd],
                "a_cmd_norm": round(a_cmd_norm, 4),
                "a_pursuit": [round(float(x), 4) for x in out.a_pursuit],
                "a_pursuit_norm": round(a_pursuit_norm, 4),
                "a_avoid": [round(float(x), 4) for x in out.a_avoid],
                "a_avoid_norm": round(a_avoid_norm, 4),
                "thrust_des": round(float(out.thrust_des), 4),
                "omega_des": [round(float(x), 4) for x in out.omega_des],
                "omega_los_norm": round(float(np.linalg.norm(out.omega_los)), 5),
                "v_closing": round(float(out.v_closing), 4),
                "dist": round(dist_target, 4),
                "obs_clearance": None if step_obs_clear == float("inf") else round(step_obs_clear, 4),
                "inekf_err": None if inekf_err is None else round(inekf_err, 4),
                "inekf_vel_err": None if inekf_vel_err is None else round(inekf_vel_err, 4),
                "occluded": bool(out.target_occluded),
                "occluded_truth": bool(occluded_truth),
                "track_id": out.target_track_id,
            }
        )

        wind = np.array([0.0, wind_amp * np.sin(step * 0.1), wind_amp * 0.3 * np.cos(step * 0.08)], dtype=np.float64)
        drone.step(thrust_des=out.thrust_des, omega_des_body=out.omega_des, dt=dt, wind_accel=wind)

        if dist_target < 1.6:
            events.append({
                "step": step,
                "t": round(t, 2),
                "level": "OK",
                "code": "INTERCEPT",
                "message": f"Target intercepted at miss distance={dist_target:.3f}m, Vc={out.v_closing:.2f}m/s",
            })
            break

    pos_rmse = float(np.sqrt(np.mean(pos_err_sq))) if pos_err_sq else 0.0
    vel_rmse = float(np.sqrt(np.mean(vel_err_sq))) if vel_err_sq else 0.0
    sat_pct = 100.0 * saturated_steps / max(len(frames_out), 1)

    result = {
        "params": params,
        "obstacles": [
            {"x": o.x, "y": o.y, "radius": o.radius, "z_min": o.z_min, "z_max": o.z_max}
            for o in obstacles
        ],
        "events": events,
        "summary": {
            "scenario": scenario,
            "steps_run": len(frames_out),
            "dt": dt,
            "min_target_dist": round(min_target_dist, 3),
            "final_dist": round(frames_out[-1]["dist"], 3) if frames_out else None,
            "min_obstacle_dist": None if min_obs_dist == float("inf") else round(min_obs_dist, 3),
            "occluded_frames": occluded_frames,
            "reacquired_after_occlusion": reacquired_after_occlusion,
            "inekf_pos_rmse": round(pos_rmse, 3),
            "inekf_vel_rmse": round(vel_rmse, 3),
            "peak_accel": round(peak_accel, 2),
            "peak_thrust": round(peak_thrust, 2),
            "peak_tilt_deg": round(peak_tilt_deg, 1),
            "saturation_pct": round(sat_pct, 1),
            "has_cam_frames": len(frames_jpeg) == len(frames_out) and len(frames_jpeg) > 0,
        },
        "frames": frames_out,
    }
    return result, frames_jpeg


def make_handler(store: SimulationStore):
    class Sim3DHandler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:  # quiet HTTP logs
            pass

        def _send_bytes(self, body: bytes, content_type: str, status: int = HTTPStatus.OK) -> None:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _send_json(self, payload: Any, status: int = HTTPStatus.OK) -> None:
            self._send_bytes(json.dumps(payload).encode("utf-8"), "application/json; charset=utf-8", status)

        def do_GET(self) -> None:
            parsed = urlparse(self.path)
            path = parsed.path

            if path == "/" or path == "/index.html":
                index_file = WEB_DIR / "index.html"
                if not index_file.exists():
                    self._send_json({"error": "web/index.html not found"}, HTTPStatus.NOT_FOUND)
                    return
                self._send_bytes(index_file.read_bytes(), "text/html; charset=utf-8")
                return

            if path == "/api/health":
                self._send_json({"status": "ok", "has_local_three": THREE_DIR.exists()})
                return

            if path == "/api/cam_frame":
                qs = parse_qs(parsed.query)
                step_idx = int(qs.get("step", ["0"])[0])
                jpeg = store.get_frame_jpeg(step_idx)
                if jpeg is None:
                    self._send_json({"error": f"frame {step_idx} not available"}, HTTPStatus.NOT_FOUND)
                    return
                self._send_bytes(jpeg, "image/jpeg")
                return

            if path.startswith("/vendor/three/"):
                rel = path[len("/vendor/three/") :]
                target = (THREE_DIR / rel).resolve()
                if not target.is_relative_to(THREE_DIR.resolve()) or not target.is_file():
                    self._send_json({"error": "Three.js asset not found"}, HTTPStatus.NOT_FOUND)
                    return
                mime, _ = mimetypes.guess_type(str(target))
                if target.suffix == ".js":
                    mime = "application/javascript; charset=utf-8"
                self._send_bytes(target.read_bytes(), mime or "application/octet-stream")
                return

            self._send_json({"error": "Not found"}, HTTPStatus.NOT_FOUND)

        def do_POST(self) -> None:
            parsed = urlparse(self.path)
            if parsed.path != "/api/simulate":
                self._send_json({"error": "Not found"}, HTTPStatus.NOT_FOUND)
                return

            length = int(self.headers.get("Content-Length", "0"))
            raw_body = self.rfile.read(length) if length > 0 else b"{}"
            try:
                body = json.loads(raw_body.decode("utf-8"))
            except json.JSONDecodeError as exc:
                self._send_json({"error": f"Invalid JSON: {exc}"}, HTTPStatus.BAD_REQUEST)
                return

            render_cam = bool(body.pop("render_cam", True))
            try:
                result, frames_jpeg = simulate_episode(body, render_cam=render_cam)
            except Exception as exc:
                self._send_json({"error": str(exc)}, HTTPStatus.BAD_REQUEST)
                return

            store.set_episode(result, frames_jpeg)
            self._send_json(result)

    return Sim3DHandler


def create_server(host: str = "127.0.0.1", port: int = 8766) -> ThreadingHTTPServer:
    store = SimulationStore()
    return ThreadingHTTPServer((host, port), make_handler(store))


def main() -> None:
    parser = argparse.ArgumentParser(description="Interactive 3D Guidance Simulator Web Server")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--open-browser", action="store_true")
    args = parser.parse_args()

    server = create_server(args.host, args.port)
    url = f"http://{args.host}:{server.server_address[1]}"
    print(f"3D Guidance Simulator running at {url}")
    print("Press Ctrl+C to stop.")
    if args.open_browser:
        threading.Timer(0.6, lambda: webbrowser.open(url)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
