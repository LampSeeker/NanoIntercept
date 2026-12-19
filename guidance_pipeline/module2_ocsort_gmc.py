"""Module 2: OC-SORT multi-object tracker with Masked GMC, OCM direction cost, and ORU."""

from __future__ import annotations

from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

try:
    from scipy.optimize import linear_sum_assignment as _scipy_linear_sum_assignment
except ImportError:  # pragma: no cover - fallback active in environments without scipy
    _scipy_linear_sum_assignment = None


def hungarian_linear_sum_assignment(cost_matrix: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Solve the rectangular minimum-cost linear assignment problem.

    Uses ``scipy.optimize.linear_sum_assignment`` when available and falls back
    to an exact O(n^2 m) Kuhn-Munkres shortest-augmenting-path solver in NumPy.
    """
    cost = np.asarray(cost_matrix, dtype=np.float64)
    if cost.ndim != 2:
        raise ValueError(f"Expected 2D cost matrix, got shape {cost.shape}")
    if cost.size == 0:
        return np.empty(0, dtype=np.int64), np.empty(0, dtype=np.int64)

    if _scipy_linear_sum_assignment is not None:
        return _scipy_linear_sum_assignment(cost)

    transposed = False
    if cost.shape[0] > cost.shape[1]:
        cost = cost.T
        transposed = True

    n, m = cost.shape
    u = np.zeros(n + 1, dtype=np.float64)
    v = np.zeros(m + 1, dtype=np.float64)
    p = np.zeros(m + 1, dtype=np.int64)
    way = np.zeros(m + 1, dtype=np.int64)

    for i in range(1, n + 1):
        p[0] = i
        j0 = 0
        minv = np.full(m + 1, np.inf, dtype=np.float64)
        used = np.zeros(m + 1, dtype=bool)
        row_i = cost[i - 1]
        while True:
            used[j0] = True
            i0 = p[j0]
            delta = np.inf
            j1 = 0
            cur_row = cost[i0 - 1]
            for j in range(1, m + 1):
                if not used[j]:
                    cur = cur_row[j - 1] - u[i0] - v[j]
                    if cur < minv[j]:
                        minv[j] = cur
                        way[j] = j0
                    if minv[j] < delta:
                        delta = minv[j]
                        j1 = j
            for j in range(m + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while True:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
            if j0 == 0:
                break

    col_for_row = np.empty(n, dtype=np.int64)
    for j in range(1, m + 1):
        if p[j] > 0:
            col_for_row[p[j] - 1] = j - 1

    row_ind = np.arange(n, dtype=np.int64)
    col_ind = col_for_row
    if transposed:
        order = np.argsort(col_ind)
        return col_ind[order], row_ind[order]
    return row_ind, col_ind


class MaskedGMCProcessor:
    """Global Motion Compensation (GMC) that masks out foreground detections before optical flow."""

    def __init__(self, max_corners: int = 200, quality_level: float = 0.01, min_distance: int = 15):
        self.max_corners = max_corners
        self.quality_level = quality_level
        self.min_distance = min_distance
        self.prev_gray: Optional[np.ndarray] = None
        self.prev_pts: Optional[np.ndarray] = None

    def reset(self) -> None:
        self.prev_gray = None
        self.prev_pts = None

    def _create_background_mask(self, shape: Tuple[int, ...], boxes_xywh: Optional[np.ndarray]) -> np.ndarray:
        mask = np.ones(shape[:2], dtype=np.uint8) * 255
        if boxes_xywh is not None and len(boxes_xywh) > 0:
            for box in boxes_xywh:
                cx, cy, w, h = box[:4]
                x1 = int(max(0, cx - w * 0.6))
                y1 = int(max(0, cy - h * 0.6))
                x2 = int(min(shape[1], cx + w * 0.6))
                y2 = int(min(shape[0], cy + h * 0.6))
                if x2 > x1 and y2 > y1:
                    mask[y1:y2, x1:x2] = 0
        return mask

    def compute_affine(self, frame_bgr: np.ndarray, exclude_boxes_xywh: Optional[np.ndarray] = None) -> np.ndarray:
        gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY) if frame_bgr.ndim == 3 else frame_bgr
        bg_mask = self._create_background_mask(gray.shape, exclude_boxes_xywh)

        if self.prev_gray is None or self.prev_pts is None or len(self.prev_pts) < 10:
            self.prev_gray = gray
            self.prev_pts = cv2.goodFeaturesToTrack(
                gray,
                maxCorners=self.max_corners,
                qualityLevel=self.quality_level,
                minDistance=self.min_distance,
                mask=bg_mask,
            )
            return np.eye(3, dtype=np.float64)

        curr_pts, status, _ = cv2.calcOpticalFlowPyrLK(self.prev_gray, gray, self.prev_pts, None)
        affine_3x3 = np.eye(3, dtype=np.float64)
        if curr_pts is not None and status is not None:
            valid = status.reshape(-1) == 1
            valid_prev = self.prev_pts.reshape(-1, 2)[valid]
            valid_curr = curr_pts.reshape(-1, 2)[valid]
            if len(valid_prev) >= 8:
                m_2x3, inliers = cv2.estimateAffinePartial2D(valid_prev, valid_curr, method=cv2.RANSAC)
                if m_2x3 is not None and inliers is not None and int(inliers.sum()) >= 6:
                    scale = float(np.hypot(m_2x3[0, 0], m_2x3[1, 0]))
                    max_shift = 0.20 * float(max(gray.shape[:2]))
                    if 0.85 <= scale <= 1.15 and abs(m_2x3[0, 2]) <= max_shift and abs(m_2x3[1, 2]) <= max_shift:
                        affine_3x3[:2, :] = m_2x3

        self.prev_gray = gray
        self.prev_pts = cv2.goodFeaturesToTrack(
            gray,
            maxCorners=self.max_corners,
            qualityLevel=self.quality_level,
            minDistance=self.min_distance,
            mask=bg_mask,
        )
        return affine_3x3


class KalmanOCSORTTrack:
    """8-state Kalman filter ``[u, v, a, h, vu, vv, va, vh]`` with GMC, OCM, and ORU."""

    def __init__(
        self,
        track_id: int,
        init_xywh: Sequence[float],
        frame_idx: int = 0,
        score: float = 1.0,
        class_id: int = 0,
    ):
        self.id = int(track_id)
        u, v, w, h = [float(val) for val in init_xywh[:4]]
        a = w / max(h, 1e-5)

        self.x = np.array([u, v, a, h, 0.0, 0.0, 0.0, 0.0], dtype=np.float64)
        self.P = np.diag([10.0, 10.0, 1.0, 10.0, 100.0, 100.0, 10.0, 100.0])
        self.Q = np.diag([1.0, 1.0, 0.01, 1.0, 5.0, 5.0, 0.05, 5.0])
        self.R = np.diag([4.0, 4.0, 0.1, 4.0])

        self.observations: Dict[int, np.ndarray] = {frame_idx: np.array([u, v, a, h], dtype=np.float64)}
        self.snapshots: Dict[int, Tuple[np.ndarray, np.ndarray]] = {
            frame_idx: (self.x.copy(), self.P.copy())
        }
        self.last_obs_frame = frame_idx
        self.hits = 1
        self.age = 0
        self.time_since_update = 0
        self.score = float(score)
        self.class_id = int(class_id)

    def apply_gmc(self, affine_3x3: np.ndarray) -> None:
        """Transform state mean and error covariance using the 2D affine GMC matrix."""
        r_mat = affine_3x3[:2, :2]
        t_vec = affine_3x3[:2, 2]

        self.x[:2] = r_mat @ self.x[:2] + t_vec
        self.x[4:6] = r_mat @ self.x[4:6]

        m_tilde = np.eye(8, dtype=np.float64)
        m_tilde[:2, :2] = r_mat
        m_tilde[4:6, 4:6] = r_mat
        self.P = m_tilde @ self.P @ m_tilde.T

    def predict(self) -> np.ndarray:
        f_mat = np.eye(8, dtype=np.float64)
        for i in range(4):
            f_mat[i, i + 4] = 1.0
        self.x = f_mat @ self.x
        self.P = f_mat @ self.P @ f_mat.T + self.Q
        self.age += 1
        self.time_since_update += 1
        return self.get_xywh()

    def _kalman_update_step(self, z_meas: np.ndarray) -> None:
        h_mat = np.zeros((4, 8), dtype=np.float64)
        for i in range(4):
            h_mat[i, i] = 1.0
        y = z_meas - (h_mat @ self.x)
        s_mat = h_mat @ self.P @ h_mat.T + self.R
        k_gain = self.P @ h_mat.T @ np.linalg.inv(s_mat)
        self.x = self.x + k_gain @ y
        self.P = (np.eye(8, dtype=np.float64) - k_gain @ h_mat) @ self.P

    def update_with_oru(
        self,
        frame_idx: int,
        det_xywh: Sequence[float],
        score: Optional[float] = None,
        class_id: Optional[int] = None,
    ) -> None:
        """Update track with Observation-centric Re-Update (ORU) after occlusions."""
        u, v, w, h = [float(val) for val in det_xywh[:4]]
        z_t2 = np.array([u, v, w / max(h, 1e-5), h], dtype=np.float64)
        gap = frame_idx - self.last_obs_frame

        if gap > 1 and self.last_obs_frame in self.snapshots:
            z_t1 = self.observations[self.last_obs_frame]
            snap_x, snap_p = self.snapshots[self.last_obs_frame]
            self.x = snap_x.copy()
            self.P = snap_p.copy()
            for step in range(1, gap + 1):
                f_mat = np.eye(8, dtype=np.float64)
                for i in range(4):
                    f_mat[i, i + 4] = 1.0
                self.x = f_mat @ self.x
                self.P = f_mat @ self.P @ f_mat.T + self.Q
                z_virtual = z_t1 + (step / float(gap)) * (z_t2 - z_t1)
                self._kalman_update_step(z_virtual)
        else:
            self._kalman_update_step(z_t2)

        self.observations[frame_idx] = z_t2
        self.snapshots[frame_idx] = (self.x.copy(), self.P.copy())
        self.last_obs_frame = frame_idx
        self.hits += 1
        self.time_since_update = 0
        if score is not None:
            self.score = float(score)
        if class_id is not None:
            self.class_id = int(class_id)

    def get_ocm_direction(self, delta_t: int = 3) -> Optional[np.ndarray]:
        frames = sorted(self.observations.keys())
        if len(frames) < 2:
            return None
        f_end = frames[-1]
        f_start = frames[max(0, len(frames) - 1 - delta_t)]
        vec = self.observations[f_end][:2] - self.observations[f_start][:2]
        norm = float(np.linalg.norm(vec))
        return vec / norm if norm > 1e-5 else None

    def get_xywh(self) -> np.ndarray:
        u, v, a, h = self.x[:4]
        return np.array([u, v, max(a * h, 1e-5), max(h, 1e-5)], dtype=np.float64)


def _xywh_iou(b1: Sequence[float], b2: Sequence[float]) -> float:
    x1_min, y1_min = b1[0] - b1[2] / 2.0, b1[1] - b1[3] / 2.0
    x1_max, y1_max = b1[0] + b1[2] / 2.0, b1[1] + b1[3] / 2.0
    x2_min, y2_min = b2[0] - b2[2] / 2.0, b2[1] - b2[3] / 2.0
    x2_max, y2_max = b2[0] + b2[2] / 2.0, b2[1] + b2[3] / 2.0

    inter_w = max(0.0, min(x1_max, x2_max) - max(x1_min, x2_min))
    inter_h = max(0.0, min(y1_max, y2_max) - max(y1_min, y2_min))
    inter_area = inter_w * inter_h
    union_area = b1[2] * b1[3] + b2[2] * b2[3] - inter_area + 1e-7
    return float(inter_area / union_area)


def compute_ocm_iou_cost_matrix(
    tracks: Sequence[KalmanOCSORTTrack],
    detections_xywh: np.ndarray,
    lambda_ocm: float = 0.2,
) -> np.ndarray:
    """Build association cost matrix combining negative IoU and OCM angular penalty."""
    cost_matrix = np.zeros((len(tracks), len(detections_xywh)), dtype=np.float64)
    for i, trk in enumerate(tracks):
        pred_box = trk.get_xywh()
        v_obs = trk.get_ocm_direction()
        last_uv = trk.observations[trk.last_obs_frame][:2]

        for j, det_box in enumerate(detections_xywh):
            iou = _xywh_iou(pred_box, det_box)
            ocm_cost = 0.0
            if v_obs is not None:
                v_cand = det_box[:2] - last_uv
                norm = float(np.linalg.norm(v_cand))
                if norm > 1e-5:
                    cos_sim = float(np.clip(np.dot(v_obs, v_cand / norm), -1.0, 1.0))
                    ocm_cost = float(np.arccos(cos_sim) / np.pi)
            cost_matrix[i, j] = -iou + lambda_ocm * ocm_cost
    return cost_matrix


class OCSORTTracker:
    """Complete OC-SORT + Masked GMC multi-object tracker."""

    def __init__(
        self,
        iou_threshold: float = 0.2,
        lambda_ocm: float = 0.2,
        max_age: int = 30,
        min_hits: int = 1,
        use_gmc: bool = True,
    ):
        self.iou_threshold = iou_threshold
        self.lambda_ocm = lambda_ocm
        self.max_age = max_age
        self.min_hits = min_hits
        self.use_gmc = use_gmc
        self.gmc = MaskedGMCProcessor() if use_gmc else None
        self.tracks: List[KalmanOCSORTTrack] = []
        self._next_id = 1
        self.frame_count = 0

    def reset(self) -> None:
        self.tracks.clear()
        self._next_id = 1
        self.frame_count = 0
        if self.gmc is not None:
            self.gmc.reset()

    def update(
        self,
        detections: np.ndarray,
        frame_bgr: Optional[np.ndarray] = None,
    ) -> np.ndarray:
        """Advance one frame and return active tracks ``[cx, cy, w, h, track_id, score, class_id]``.

        Args:
            detections: Array of shape ``(M, 4+)`` with ``[cx, cy, w, h]`` or
                ``[cx, cy, w, h, score, class_id]``.
            frame_bgr: Optional BGR image frame for Masked GMC affine estimation.
        """
        det_arr = np.asarray(detections, dtype=np.float64)
        if det_arr.size == 0:
            det_arr = np.empty((0, 6), dtype=np.float64)
        elif det_arr.ndim == 1:
            det_arr = det_arr[None, :]

        boxes_xywh = det_arr[:, :4] if len(det_arr) > 0 else np.empty((0, 4), dtype=np.float64)
        scores = det_arr[:, 4] if det_arr.shape[1] >= 5 else np.ones(len(det_arr), dtype=np.float64)
        class_ids = det_arr[:, 5].astype(int) if det_arr.shape[1] >= 6 else np.zeros(len(det_arr), dtype=int)

        if self.gmc is not None and frame_bgr is not None:
            affine = self.gmc.compute_affine(frame_bgr, exclude_boxes_xywh=boxes_xywh)
            for trk in self.tracks:
                trk.apply_gmc(affine)

        for trk in self.tracks:
            trk.predict()

        matched_tracks = set()
        matched_dets = set()

        if len(self.tracks) > 0 and len(boxes_xywh) > 0:
            cost_matrix = compute_ocm_iou_cost_matrix(self.tracks, boxes_xywh, lambda_ocm=self.lambda_ocm)
            row_ind, col_ind = hungarian_linear_sum_assignment(cost_matrix)
            for r, c in zip(row_ind, col_ind):
                iou = _xywh_iou(self.tracks[r].get_xywh(), boxes_xywh[c])
                if iou >= self.iou_threshold:
                    self.tracks[r].update_with_oru(
                        self.frame_count,
                        boxes_xywh[c],
                        score=float(scores[c]),
                        class_id=int(class_ids[c]),
                    )
                    matched_tracks.add(int(r))
                    matched_dets.add(int(c))

            # Secondary re-association for small targets / post-occlusion drift where IoU is 0
            unmatched_trks = [i for i in range(len(self.tracks)) if i not in matched_tracks]
            unmatched_dets = [j for j in range(len(boxes_xywh)) if j not in matched_dets]
            if unmatched_trks and unmatched_dets:
                sub_tracks = [self.tracks[i] for i in unmatched_trks]
                sub_dets = boxes_xywh[unmatched_dets]
                dist_cost = np.full((len(sub_tracks), len(sub_dets)), 1e6, dtype=np.float64)
                for ii, trk in enumerate(sub_tracks):
                    t_box = trk.get_xywh()
                    gate_px = max(35.0, 3.0 * max(t_box[2], t_box[3]))
                    v_obs = trk.get_ocm_direction()
                    last_uv = trk.observations[trk.last_obs_frame][:2]
                    for jj, d_box in enumerate(sub_dets):
                        dist_px = float(np.linalg.norm(t_box[:2] - d_box[:2]))
                        size_ratio = max(d_box[2], 1.0) / max(t_box[2], 1.0)
                        if dist_px <= gate_px and 0.4 <= size_ratio <= 2.5:
                            ocm_pen = 0.0
                            if v_obs is not None:
                                v_cand = d_box[:2] - last_uv
                                n_c = float(np.linalg.norm(v_cand))
                                if n_c > 1e-5:
                                    cos_s = float(np.clip(np.dot(v_obs, v_cand / n_c), -1.0, 1.0))
                                    ocm_pen = float(np.arccos(cos_s) / np.pi)
                            dist_cost[ii, jj] = (dist_px / gate_px) + self.lambda_ocm * ocm_pen
                r2, c2 = hungarian_linear_sum_assignment(dist_cost)
                for ii, jj in zip(r2, c2):
                    if dist_cost[ii, jj] < 1e5:
                        orig_r = unmatched_trks[int(ii)]
                        orig_c = unmatched_dets[int(jj)]
                        self.tracks[orig_r].update_with_oru(
                            self.frame_count,
                            boxes_xywh[orig_c],
                            score=float(scores[orig_c]),
                            class_id=int(class_ids[orig_c]),
                        )
                        matched_tracks.add(orig_r)
                        matched_dets.add(orig_c)

        for j in range(len(boxes_xywh)):
            if j not in matched_dets:
                new_trk = KalmanOCSORTTrack(
                    track_id=self._next_id,
                    init_xywh=boxes_xywh[j],
                    frame_idx=self.frame_count,
                    score=float(scores[j]),
                    class_id=int(class_ids[j]),
                )
                self._next_id += 1
                self.tracks.append(new_trk)

        self.tracks = [t for t in self.tracks if t.time_since_update <= self.max_age]
        self.frame_count += 1

        outputs = []
        for trk in self.tracks:
            if trk.time_since_update == 0 and (trk.hits >= self.min_hits or self.frame_count <= self.min_hits):
                box = trk.get_xywh()
                outputs.append([box[0], box[1], box[2], box[3], float(trk.id), trk.score, float(trk.class_id)])

        if not outputs:
            return np.empty((0, 7), dtype=np.float64)
        return np.asarray(outputs, dtype=np.float64)
