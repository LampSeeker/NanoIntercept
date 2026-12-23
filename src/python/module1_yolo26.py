"""Module 1: YOLO26 NMS-Free inference postprocessing, ONNX wrapper, STAL, ProgLoss, and MuSGD."""

from __future__ import annotations

from pathlib import Path
from typing import Optional, Tuple, Union

import cv2
import numpy as np

try:
    import torch
    import torch.nn as nn

    HAS_TORCH = True
except ImportError:  # pragma: no cover - optional runtime dependency
    torch = None
    nn = None
    HAS_TORCH = False


def _sigmoid(x: np.ndarray) -> np.ndarray:
    return 1.0 / (1.0 + np.exp(-np.clip(x, -80.0, 80.0)))


def yolo26_postprocess(
    raw_output: np.ndarray,
    conf_thres: float = 0.35,
    top_k: int = 300,
    apply_sigmoid: bool = False,
) -> np.ndarray:
    """Extract top-K NMS-free detections from a YOLO26 raw tensor.

    Args:
        raw_output: Tensor of shape ``(1, 4 + num_classes, N)`` or ``(4 + num_classes, N)``,
            where box channels are ``[cx, cy, w, h]``.
        conf_thres: Minimum confidence score threshold.
        top_k: Maximum candidate count retained before thresholding (YOLO26 default: 300).
        apply_sigmoid: Apply logistic sigmoid to class channels if raw logits are provided.

    Returns:
        Array of shape ``(M, 6)`` with columns ``[cx, cy, w, h, score, class_id]``
        sorted in descending order of confidence score.
    """
    arr = np.asarray(raw_output, dtype=np.float64)
    if arr.ndim == 3:
        if arr.shape[0] != 1:
            raise ValueError(f"Expected batch size 1, got shape {arr.shape}")
        preds = np.squeeze(arr, axis=0).T
    elif arr.ndim == 2:
        preds = arr.T
    else:
        raise ValueError(f"Expected 2D or 3D raw_output, got shape {arr.shape}")

    if preds.shape[1] < 5:
        raise ValueError(f"Expected at least 5 channels (4 box + >=1 class), got {preds.shape[1]}")

    boxes = preds[:, :4]
    class_scores = _sigmoid(preds[:, 4:]) if apply_sigmoid else preds[:, 4:]

    class_ids = np.argmax(class_scores, axis=1)
    max_scores = np.max(class_scores, axis=1)

    if len(max_scores) > top_k:
        top_indices = np.argpartition(max_scores, -top_k)[-top_k:]
    else:
        top_indices = np.arange(len(max_scores))

    top_boxes = boxes[top_indices]
    top_scores = max_scores[top_indices]
    top_class_ids = class_ids[top_indices]

    valid_mask = top_scores >= conf_thres
    if not np.any(valid_mask):
        return np.empty((0, 6), dtype=np.float64)

    final_boxes = top_boxes[valid_mask]
    final_scores = top_scores[valid_mask]
    final_classes = top_class_ids[valid_mask]

    order = np.argsort(final_scores)[::-1]
    return np.column_stack((final_boxes[order], final_scores[order], final_classes[order]))


def yolo26_dual_output_postprocess(
    logits: np.ndarray,
    pred_boxes: np.ndarray,
    frame_shape: Tuple[int, int],
    input_size: int = 640,
    pad_info: Optional[Tuple[int, int, int, int]] = None,
    conf_thres: float = 0.35,
    top_k: int = 300,
) -> np.ndarray:
    """Postprocess dual-head ONNX outputs ``(logits, pred_boxes)`` into pixel ``[cx, cy, w, h, score, class_id]``.

    Compatible with the exported ``yolo26n.onnx`` model in ``tools/models/yolo26n.onnx``
    where ``logits`` has shape ``(1, 300, C)`` and ``pred_boxes`` has shape ``(1, 300, 4)``
    in normalized ``[0, 1]`` center coordinates on the letterboxed ``input_size x input_size`` canvas.
    """
    logits_arr = np.asarray(logits, dtype=np.float64)
    boxes_arr = np.asarray(pred_boxes, dtype=np.float64)
    if logits_arr.ndim == 3:
        logits_arr = logits_arr[0]
    if boxes_arr.ndim == 3:
        boxes_arr = boxes_arr[0]

    scores_mat = _sigmoid(logits_arr)
    class_ids = np.argmax(scores_mat, axis=1)
    max_scores = np.max(scores_mat, axis=1)

    if len(max_scores) > top_k:
        top_idx = np.argpartition(max_scores, -top_k)[-top_k:]
        boxes_arr = boxes_arr[top_idx]
        max_scores = max_scores[top_idx]
        class_ids = class_ids[top_idx]

    valid = max_scores >= conf_thres
    if not np.any(valid):
        return np.empty((0, 6), dtype=np.float64)

    boxes_arr = boxes_arr[valid] * float(input_size)
    max_scores = max_scores[valid]
    class_ids = class_ids[valid]

    frame_h, frame_w = frame_shape[:2]
    if pad_info is None:
        scale = input_size / max(frame_h, frame_w)
        resized_w = max(1, round(frame_w * scale))
        resized_h = max(1, round(frame_h * scale))
        left = (input_size - resized_w) // 2
        top = (input_size - resized_h) // 2
    else:
        left, top, resized_w, resized_h = pad_info

    cx = (boxes_arr[:, 0] - left) * (frame_w / float(resized_w))
    cy = (boxes_arr[:, 1] - top) * (frame_h / float(resized_h))
    bw = boxes_arr[:, 2] * (frame_w / float(resized_w))
    bh = boxes_arr[:, 3] * (frame_h / float(resized_h))

    cx = np.clip(cx, 0.0, float(frame_w))
    cy = np.clip(cy, 0.0, float(frame_h))
    bw = np.clip(bw, 0.0, float(frame_w))
    bh = np.clip(bh, 0.0, float(frame_h))

    keep = (bw > 1.0) & (bh > 1.0)
    if not np.any(keep):
        return np.empty((0, 6), dtype=np.float64)

    order = np.argsort(max_scores[keep])[::-1]
    return np.column_stack((cx[keep][order], cy[keep][order], bw[keep][order], bh[keep][order], max_scores[keep][order], class_ids[keep][order]))


class YOLO26ONNXDetector:
    """NMS-free YOLO26 ONNX Runtime detector wrapper."""

    def __init__(self, model_path: Union[str, Path], provider: str = "CPUExecutionProvider", input_size: int = 640):
        import onnxruntime as ort

        self.model_path = Path(model_path)
        if not self.model_path.exists():
            raise FileNotFoundError(f"YOLO26 ONNX model not found: {self.model_path}")

        options = ort.SessionOptions()
        options.enable_mem_pattern = False
        options.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
        self.session = ort.InferenceSession(str(self.model_path), options, providers=[provider])
        self.input_name = self.session.get_inputs()[0].name
        self.output_names = [out.name for out in self.session.get_outputs()]
        self.input_size = input_size

    def preprocess(self, frame_bgr: np.ndarray) -> Tuple[np.ndarray, Tuple[int, int, int, int]]:
        frame_h, frame_w = frame_bgr.shape[:2]
        scale = self.input_size / max(frame_h, frame_w)
        resized_w = max(1, round(frame_w * scale))
        resized_h = max(1, round(frame_h * scale))
        left = (self.input_size - resized_w) // 2
        top = (self.input_size - resized_h) // 2

        canvas = np.full((self.input_size, self.input_size, 3), 114, dtype=np.uint8)
        canvas[top : top + resized_h, left : left + resized_w] = cv2.resize(frame_bgr, (resized_w, resized_h))
        tensor = np.ascontiguousarray(canvas[:, :, ::-1].transpose(2, 0, 1)[None], dtype=np.float32) / 255.0
        return tensor, (left, top, resized_w, resized_h)

    def detect(self, frame_bgr: np.ndarray, conf_thres: float = 0.35, top_k: int = 300) -> np.ndarray:
        tensor, pad_info = self.preprocess(frame_bgr)
        outputs = self.session.run(self.output_names, {self.input_name: tensor})
        if len(outputs) == 2:
            return yolo26_dual_output_postprocess(
                outputs[0],
                outputs[1],
                frame_shape=frame_bgr.shape[:2],
                input_size=self.input_size,
                pad_info=pad_info,
                conf_thres=conf_thres,
                top_k=top_k,
            )
        return yolo26_postprocess(outputs[0], conf_thres=conf_thres, top_k=top_k)


def _newton_schulz_numpy(G: np.ndarray, steps: int = 5) -> np.ndarray:
    if G.ndim != 2:
        raise ValueError(f"Expected 2D gradient matrix, got shape {G.shape}")
    a, b, c = (3.4445, -4.7750, 2.0315)
    X = np.asarray(G, dtype=np.float64).copy()
    norm = float(np.linalg.norm(X))
    X /= norm + 1e-7
    transposed = X.shape[0] > X.shape[1]
    if transposed:
        X = X.T
    for _ in range(steps):
        A = X @ X.T
        B = b * A + c * (A @ A)
        X = a * X + B @ X
    if transposed:
        X = X.T
    return X.astype(G.dtype if np.issubdtype(G.dtype, np.floating) else np.float64)


def newton_schulz_orthogonalize(G, steps: int = 5):
    """Orthogonalize a 2D gradient matrix via Newton-Schulz iterations (MuSGD core)."""
    if HAS_TORCH and isinstance(G, torch.Tensor):
        assert G.ndim == 2
        a, b, c = (3.4445, -4.7750, 2.0315)
        X = G.bfloat16()
        X = X / (X.norm() + 1e-7)
        transposed = G.size(0) > G.size(1)
        if transposed:
            X = X.T
        for _ in range(steps):
            A = X @ X.T
            B = b * A + c * (A @ A)
            X = a * X + B @ X
        if transposed:
            X = X.T
        return X.to(G.dtype)
    return _newton_schulz_numpy(np.asarray(G), steps=steps)


def compute_progloss(
    current_epoch: int,
    total_epochs: int,
    loss_o2m: float,
    loss_o2o: float,
) -> float:
    """Progressive Loss Balancing (ProgLoss): shifts weight from o2m (0.8->0.2) to o2o (0.2->0.8)."""
    progress = min(max(current_epoch / max(total_epochs, 1), 0.0), 1.0)
    lambda_weight = 0.2 + 0.6 * progress
    return (1.0 - lambda_weight) * loss_o2m + lambda_weight * loss_o2o


def _box_iou_numpy(box1: np.ndarray, box2: np.ndarray) -> np.ndarray:
    area1 = np.maximum(0.0, box1[:, 2] - box1[:, 0]) * np.maximum(0.0, box1[:, 3] - box1[:, 1])
    area2 = np.maximum(0.0, box2[:, 2] - box2[:, 0]) * np.maximum(0.0, box2[:, 3] - box2[:, 1])
    lt = np.maximum(box1[:, None, :2], box2[None, :, :2])
    rb = np.minimum(box1[:, None, 2:], box2[None, :, 2:])
    wh = np.maximum(0.0, rb - lt)
    inter = wh[:, :, 0] * wh[:, :, 1]
    return inter / (area1[:, None] + area2[None, :] - inter + 1e-7)


class YOLO26TrainingLossNumpy:
    """Pure-NumPy reference implementation of STAL label assignment and ProgLoss."""

    def __init__(self, total_epochs: int = 300, alpha: float = 0.5, beta: float = 6.0):
        self.total_epochs = total_epochs
        self.alpha = alpha
        self.beta = beta

    def compute_stal_assignment(
        self,
        pred_scores: np.ndarray,
        pred_boxes: np.ndarray,
        gt_boxes: np.ndarray,
        gt_labels: np.ndarray,
        anchor_points: np.ndarray,
        topk: int = 10,
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Small-Target-Aware Label Assignment (STAL).

        Targets smaller than 8x8 pixels are forced to receive at least 4 nearest anchor points.
        """
        num_gt = gt_boxes.shape[0]
        gt_w = gt_boxes[:, 2] - gt_boxes[:, 0]
        gt_h = gt_boxes[:, 3] - gt_boxes[:, 1]
        is_small_target = (gt_w < 8.0) | (gt_h < 8.0)

        ap = anchor_points[None, :, :]
        gt = gt_boxes[:, None, :]
        in_box_mask = (
            (ap[..., 0] >= gt[..., 0])
            & (ap[..., 0] <= gt[..., 2])
            & (ap[..., 1] >= gt[..., 1])
            & (ap[..., 1] <= gt[..., 3])
        )

        gt_centers = np.stack(
            [(gt_boxes[:, 0] + gt_boxes[:, 2]) / 2.0, (gt_boxes[:, 1] + gt_boxes[:, 3]) / 2.0],
            axis=-1,
        )
        dists = np.linalg.norm(gt_centers[:, None, :] - anchor_points[None, :, :], axis=-1)

        for i in range(num_gt):
            if is_small_target[i] and int(in_box_mask[i].sum()) < 4:
                nearest_4 = np.argsort(dists[i])[: min(4, anchor_points.shape[0])]
                in_box_mask[i, nearest_4] = True

        ious = _box_iou_numpy(gt_boxes, pred_boxes)
        cls_probs = _sigmoid(pred_scores)[:, gt_labels].T
        align_metric = (cls_probs ** self.alpha) * (ious ** self.beta) * in_box_mask.astype(np.float64)

        k_m = min(topk, anchor_points.shape[0])
        o2m_idx = np.argsort(-align_metric, axis=-1)[:, :k_m]
        o2o_idx = np.argsort(-align_metric, axis=-1)[:, :1]
        return o2m_idx, o2o_idx, align_metric

    def forward(self, current_epoch: int, loss_o2m: float, loss_o2o: float) -> float:
        return compute_progloss(current_epoch, self.total_epochs, loss_o2m, loss_o2o)


if HAS_TORCH:  # pragma: no cover - active when PyTorch is installed

    class YOLO26TrainingLoss(nn.Module):
        """PyTorch implementation of STAL and ProgLoss matching the specification."""

        def __init__(self, total_epochs: int = 300, alpha: float = 0.5, beta: float = 6.0):
            super().__init__()
            self.total_epochs = total_epochs
            self.alpha = alpha
            self.beta = beta

        def compute_stal_assignment(self, pred_scores, pred_boxes, gt_boxes, gt_labels, anchor_points, topk: int = 10):
            num_gt = gt_boxes.shape[0]
            gt_w = gt_boxes[:, 2] - gt_boxes[:, 0]
            gt_h = gt_boxes[:, 3] - gt_boxes[:, 1]
            is_small_target = (gt_w < 8.0) | (gt_h < 8.0)

            ap = anchor_points.unsqueeze(0)
            gt = gt_boxes.unsqueeze(1)
            in_box_mask = (
                (ap[..., 0] >= gt[..., 0])
                & (ap[..., 0] <= gt[..., 2])
                & (ap[..., 1] >= gt[..., 1])
                & (ap[..., 1] <= gt[..., 3])
            )

            gt_centers = torch.stack(
                [(gt_boxes[:, 0] + gt_boxes[:, 2]) / 2, (gt_boxes[:, 1] + gt_boxes[:, 3]) / 2],
                dim=-1,
            )
            dists = torch.cdist(gt_centers, anchor_points)

            for i in range(num_gt):
                if is_small_target[i] and in_box_mask[i].sum() < 4:
                    _, nearest_4_idx = torch.topk(dists[i], k=min(4, anchor_points.shape[0]), largest=False)
                    in_box_mask[i, nearest_4_idx] = True

            ious = self._box_iou(gt_boxes, pred_boxes)
            cls_probs = pred_scores.sigmoid()[:, gt_labels].T
            align_metric = (cls_probs ** self.alpha) * (ious ** self.beta) * in_box_mask.float()

            _, o2m_idx = torch.topk(align_metric, k=min(topk, anchor_points.shape[0]), dim=-1)
            _, o2o_idx = torch.topk(align_metric, k=1, dim=-1)
            return o2m_idx, o2o_idx, align_metric

        def forward(self, current_epoch: int, loss_o2m, loss_o2o):
            progress = min(current_epoch / self.total_epochs, 1.0)
            lambda_weight = 0.2 + 0.6 * progress
            return (1.0 - lambda_weight) * loss_o2m + lambda_weight * loss_o2o

        def _box_iou(self, box1, box2):
            area1 = (box1[:, 2] - box1[:, 0]) * (box1[:, 3] - box1[:, 1])
            area2 = (box2[:, 2] - box2[:, 0]) * (box2[:, 3] - box2[:, 1])
            lt = torch.max(box1[:, None, :2], box2[:, :2])
            rb = torch.min(box1[:, None, 2:], box2[:, 2:])
            wh = (rb - lt).clamp(min=0)
            inter = wh[:, :, 0] * wh[:, :, 1]
            return inter / (area1[:, None] + area2 - inter + 1e-7)
