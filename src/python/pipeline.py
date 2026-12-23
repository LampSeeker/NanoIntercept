"""End-to-end integration of Modules 1-4: YOLO26 -> OC-SORT+GMC -> InEKF(+KalmanNet) -> 3D PNG/APN."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Optional, Sequence, Tuple

import numpy as np

from .module1_yolo26 import yolo26_postprocess
from .module2_ocsort_gmc import OCSORTTracker
from .module3_inekf_kalmannet import KalmanNetGainEstimatorNumpy, TargetInEKF
from .module4_guidance_3d import GuidanceController3D


@dataclass
class PipelineOutput:
    """Outputs produced at each control cycle by ``AutonomousGuidancePipeline``."""

    tracks: np.ndarray
    target_track_id: Optional[int]
    target_occluded: bool
    target_future_pos: Optional[np.ndarray]
    target_vel: Optional[np.ndarray]
    a_pursuit: np.ndarray
    a_avoid: np.ndarray
    a_cmd: np.ndarray
    thrust_des: float
    omega_des: np.ndarray
    R_des: np.ndarray
    omega_los: np.ndarray
    v_closing: float


class AutonomousGuidancePipeline:
    """Closed-loop vision-to-attitude-rate guidance pipeline combining Modules 1 through 4."""

    def __init__(
        self,
        fx: float = 600.0,
        fy: float = 600.0,
        cx: float = 320.0,
        cy: float = 240.0,
        target_real_width: float = 0.45,
        cam_to_body_rot: Optional[np.ndarray] = None,
        conf_thres: float = 0.35,
        top_k: int = 300,
        iou_threshold: float = 0.2,
        lambda_ocm: float = 0.2,
        max_age: int = 30,
        use_gmc: bool = True,
        use_kalman_net: bool = False,
        nav_constant: float = 4.0,
        max_accel: float = 15.0,
        mass_kg: float = 1.2,
        attitude_kp: float = 6.0,
        safe_radius: float = 3.0,
        latency_sec: float = 0.035,
    ):
        self.conf_thres = conf_thres
        self.top_k = top_k
        self.safe_radius = safe_radius
        self.latency_sec = latency_sec

        self.tracker = OCSORTTracker(
            iou_threshold=iou_threshold,
            lambda_ocm=lambda_ocm,
            max_age=max_age,
            min_hits=1,
            use_gmc=use_gmc,
        )
        self.estimators: Dict[int, TargetInEKF] = {}
        self.fx = fx
        self.fy = fy
        self.cx = cx
        self.cy = cy
        self.target_real_width = target_real_width
        self.cam_to_body_rot = cam_to_body_rot
        self.kalman_net = KalmanNetGainEstimatorNumpy() if use_kalman_net else None

        self.guidance = GuidanceController3D(
            nav_constant=nav_constant,
            max_accel=max_accel,
            mass_kg=mass_kg,
            attitude_kp=attitude_kp,
        )
        self.locked_track_id: Optional[int] = None

    def reset(self) -> None:
        self.tracker.reset()
        self.estimators.clear()
        self.locked_track_id = None
        if self.kalman_net is not None:
            self.kalman_net.reset_hidden()

    def _get_or_create_estimator(self, track_id: int) -> TargetInEKF:
        if track_id not in self.estimators:
            self.estimators[track_id] = TargetInEKF(
                fx=self.fx,
                fy=self.fy,
                cx=self.cx,
                cy=self.cy,
                target_real_width=self.target_real_width,
                cam_to_body_rot=self.cam_to_body_rot,
            )
        return self.estimators[track_id]

    def _select_target_track(
        self,
        tracks: np.ndarray,
        preferred_track_id: Optional[int] = None,
    ) -> Optional[np.ndarray]:
        if len(tracks) == 0:
            return None
        wanted_id = preferred_track_id if preferred_track_id is not None else self.locked_track_id
        if wanted_id is not None:
            matches = tracks[tracks[:, 4].astype(int) == int(wanted_id)]
            if len(matches) > 0:
                return matches[0]
            # Keep waiting on the locked track while it is still alive in the tracker (brief miss/occlusion)
            if any(t.id == int(wanted_id) and t.time_since_update <= 5 for t in self.tracker.tracks):
                return None
        best_idx = int(np.argmax(tracks[:, 5]))
        self.locked_track_id = int(tracks[best_idx, 4])
        return tracks[best_idx]

    def step_from_raw_yolo(
        self,
        raw_yolo_output: np.ndarray,
        self_pos: Sequence[float],
        self_vel: Sequence[float],
        self_rot: np.ndarray,
        frame_bgr: Optional[np.ndarray] = None,
        dt: float = 0.02,
        omega_self: Optional[Sequence[float]] = None,
        shutter_dt: float = 0.0,
        preferred_track_id: Optional[int] = None,
        obstacle_states: Optional[Sequence[Tuple[Sequence[float], Sequence[float]]]] = None,
        target_accel_est: Optional[Sequence[float]] = None,
    ) -> PipelineOutput:
        detections = yolo26_postprocess(raw_yolo_output, conf_thres=self.conf_thres, top_k=self.top_k)
        return self.step_from_detections(
            detections=detections,
            self_pos=self_pos,
            self_vel=self_vel,
            self_rot=self_rot,
            frame_bgr=frame_bgr,
            dt=dt,
            omega_self=omega_self,
            shutter_dt=shutter_dt,
            preferred_track_id=preferred_track_id,
            obstacle_states=obstacle_states,
            target_accel_est=target_accel_est,
        )

    def step_from_detections(
        self,
        detections: np.ndarray,
        self_pos: Sequence[float],
        self_vel: Sequence[float],
        self_rot: np.ndarray,
        frame_bgr: Optional[np.ndarray] = None,
        dt: float = 0.02,
        omega_self: Optional[Sequence[float]] = None,
        shutter_dt: float = 0.0,
        preferred_track_id: Optional[int] = None,
        obstacle_states: Optional[Sequence[Tuple[Sequence[float], Sequence[float]]]] = None,
        target_accel_est: Optional[Sequence[float]] = None,
    ) -> PipelineOutput:
        p_self = np.asarray(self_pos, dtype=np.float64)
        v_self = np.asarray(self_vel, dtype=np.float64)
        r_self = np.asarray(self_rot, dtype=np.float64)

        tracks = self.tracker.update(detections, frame_bgr=frame_bgr)
        selected = self._select_target_track(tracks, preferred_track_id=preferred_track_id)

        target_occluded = False
        target_future_pos: Optional[np.ndarray] = None
        target_vel: Optional[np.ndarray] = None
        a_pursuit = np.zeros(3, dtype=np.float64)
        omega_los = np.zeros(3, dtype=np.float64)
        v_closing = 0.0
        los_vec = r_self[:, 0].copy()

        if selected is not None:
            tid = int(selected[4])
            self.locked_track_id = tid
            est = self._get_or_create_estimator(tid)
            target_future_pos, target_vel = est.update(
                uv=selected[:2],
                w_px=float(selected[2]),
                self_pos_world=p_self,
                self_rot_world=r_self,
                dt=dt,
                latency_sec=self.latency_sec,
                omega_self=omega_self,
                shutter_dt=shutter_dt,
                target_accel_est=target_accel_est,
                kalman_net=self.kalman_net,
            )
            a_pursuit, omega_los, v_closing = self.guidance.compute_pursuit_accel(
                self_pos=p_self,
                self_vel=v_self,
                target_pos=target_future_pos,
                target_vel=target_vel,
                target_accel=target_accel_est,
            )
            los_vec = target_future_pos - p_self
        elif self.locked_track_id is not None and self.locked_track_id in self.estimators:
            # Target temporarily occluded: propagate InEKF state without measurement update.
            target_occluded = True
            est = self.estimators[self.locked_track_id]
            if est.initialized:
                est.predict(dt)
                target_vel = est.X[:3, 3].copy()
                target_future_pos = est.X[:3, 4].copy() + target_vel * self.latency_sec
                a_pursuit, omega_los, v_closing = self.guidance.compute_pursuit_accel(
                    self_pos=p_self,
                    self_vel=v_self,
                    target_pos=target_future_pos,
                    target_vel=target_vel,
                    target_accel=target_accel_est,
                )
                los_vec = target_future_pos - p_self

        a_avoid = np.zeros(3, dtype=np.float64)
        avoid_buffer_scale = 1.0
        if obstacle_states:
            for obs_pos, obs_vel in obstacle_states:
                a_obs = self.guidance.compute_collision_avoidance_accel(
                    self_pos=p_self,
                    self_vel=v_self,
                    obs_pos=obs_pos,
                    obs_vel=obs_vel,
                    safe_radius=self.safe_radius,
                )
                a_avoid += a_obs

                # Prevent bang-bang chattering right at the ZEM == safe_radius boundary
                if self.safe_radius > 1e-3:
                    r_obs = np.asarray(obs_pos, dtype=np.float64) - p_self
                    dist_obs = max(float(np.linalg.norm(r_obs)), 1e-3)
                    v_rel_obs = np.asarray(obs_vel, dtype=np.float64) - v_self
                    vc_obs = -float(np.dot(v_rel_obs, r_obs / dist_obs))
                    if vc_obs > 0.1:
                        zem_obs = r_obs + v_rel_obs * (dist_obs / vc_obs)
                        zem_ratio = float(np.linalg.norm(zem_obs)) / self.safe_radius
                        if zem_ratio < 1.35:
                            avoid_buffer_scale = min(avoid_buffer_scale, max(0.0, (zem_ratio - 1.0) / 0.35))

        if float(np.linalg.norm(a_avoid)) > 1e-6:
            a_cmd = self.guidance._clip_accel(a_avoid)
        else:
            a_cmd = self.guidance._clip_accel(a_pursuit * avoid_buffer_scale)

        thrust_des, omega_des, r_des = self.guidance.accel_to_attitude_rates(
            a_cmd=a_cmd,
            self_rot_world=r_self,
            target_los_vec=los_vec,
        )

        return PipelineOutput(
            tracks=tracks,
            target_track_id=self.locked_track_id,
            target_occluded=target_occluded,
            target_future_pos=target_future_pos,
            target_vel=target_vel,
            a_pursuit=a_pursuit,
            a_avoid=a_avoid,
            a_cmd=a_cmd,
            thrust_des=thrust_des,
            omega_des=omega_des,
            R_des=r_des,
            omega_los=omega_los,
            v_closing=v_closing,
        )
