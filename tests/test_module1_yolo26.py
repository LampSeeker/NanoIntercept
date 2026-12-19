import sys
import unittest
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = ROOT.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from guidance_pipeline.module1_yolo26 import (
    YOLO26ONNXDetector,
    YOLO26TrainingLossNumpy,
    compute_progloss,
    newton_schulz_orthogonalize,
    yolo26_dual_output_postprocess,
    yolo26_postprocess,
)


class TestModule1YOLO26(unittest.TestCase):
    def test_yolo26_postprocess_topk_and_sorting(self):
        rng = np.random.default_rng(0)
        raw = np.zeros((1, 4 + 3, 8400), dtype=np.float64)
        raw[0, :4, :] = rng.uniform(50.0, 500.0, size=(4, 8400))
        raw[0, 4:, :] = rng.uniform(0.0, 0.30, size=(3, 8400))
        # Inject 5 high-confidence detections
        for idx, score in zip([10, 500, 1234, 4000, 8100], [0.91, 0.45, 0.78, 0.62, 0.99]):
            raw[0, 4 + (idx % 3), idx] = score

        dets = yolo26_postprocess(raw, conf_thres=0.35, top_k=300)
        self.assertEqual(dets.shape, (5, 6))
        self.assertTrue(np.all(dets[:-1, 4] >= dets[1:, 4]))
        self.assertAlmostEqual(dets[0, 4], 0.99, places=6)

    def test_yolo26_postprocess_empty(self):
        raw = np.zeros((1, 6, 100), dtype=np.float64)
        dets = yolo26_postprocess(raw, conf_thres=0.35, top_k=50)
        self.assertEqual(dets.shape, (0, 6))

    def test_yolo26_dual_output_unletterbox(self):
        logits = np.full((1, 5, 2), -10.0, dtype=np.float64)
        logits[0, 0, 1] = 5.0  # sigmoid(5) ~ 0.9933
        boxes = np.zeros((1, 5, 4), dtype=np.float64)
        boxes[0, 0] = [0.5, 0.5, 0.25, 0.25]  # Center of 640x640 canvas -> center of 1280x720 frame

        dets = yolo26_dual_output_postprocess(logits, boxes, frame_shape=(720, 1280), conf_thres=0.5)
        self.assertEqual(dets.shape, (1, 6))
        self.assertAlmostEqual(dets[0, 0], 640.0, places=1)
        self.assertAlmostEqual(dets[0, 1], 360.0, places=1)
        self.assertEqual(int(dets[0, 5]), 1)

    def test_newton_schulz_orthogonalization(self):
        rng = np.random.default_rng(7)
        for shape in [(16, 32), (32, 16)]:
            g = rng.normal(0.0, 2.0, size=shape)
            o = newton_schulz_orthogonalize(g, steps=5)
            s_in = np.linalg.svd(g, compute_uv=False)
            s_out = np.linalg.svd(o, compute_uv=False)
            cond_in = float(s_in.max() / s_in.min())
            cond_out = float(s_out.max() / s_out.min())
            self.assertLess(cond_out, cond_in * 0.5)
            self.assertTrue(np.all((s_out > 0.6) & (s_out < 1.2)))

    def test_stal_small_target_assignment_and_progloss(self):
        # Grid of anchors spaced 16px apart: 8, 24, 40, 56
        xs, ys = np.meshgrid(np.arange(8, 64, 16), np.arange(8, 64, 16))
        anchors = np.stack([xs.ravel(), ys.ravel()], axis=-1).astype(np.float64)
        n_anchors = anchors.shape[0]

        # Tiny 3x3 target centered between anchors -> 0 anchors fall inside [15, 15, 18, 18]
        gt_boxes = np.array([[15.0, 15.0, 18.0, 18.0]], dtype=np.float64)
        gt_labels = np.array([0], dtype=np.int64)
        pred_boxes = np.column_stack([anchors[:, 0] - 12, anchors[:, 1] - 12, anchors[:, 0] + 12, anchors[:, 1] + 12])
        pred_scores = np.full((n_anchors, 2), 2.0, dtype=np.float64)

        loss_fn = YOLO26TrainingLossNumpy(total_epochs=100)
        o2m_idx, o2o_idx, align_metric = loss_fn.compute_stal_assignment(
            pred_scores, pred_boxes, gt_boxes, gt_labels, anchors, topk=4
        )
        # STAL forces at least 4 nearest anchors to have positive alignment metric
        self.assertEqual(int(np.sum(align_metric[0] > 0.0)), 4)
        self.assertEqual(o2m_idx.shape, (1, 4))
        self.assertEqual(o2o_idx.shape, (1, 1))

        # ProgLoss weighting: 0.2 at epoch 0 -> 0.8 at final epoch
        self.assertAlmostEqual(compute_progloss(0, 100, 10.0, 0.0), 8.0, places=6)
        self.assertAlmostEqual(compute_progloss(100, 100, 10.0, 0.0), 2.0, places=6)

    def test_optional_yolo26_onnx_on_repo_assets(self):
        model_path = REPO_ROOT / "tools" / "models" / "yolo26n.onnx"
        video_path = REPO_ROOT / "tools" / "models" / "bottles.mp4"
        if not (model_path.exists() and video_path.exists()):
            self.skipTest("Repo ONNX model or sample video not present")

        cap = cv2.VideoCapture(str(video_path))
        ok, frame = cap.read()
        cap.release()
        self.assertTrue(ok)

        detector = YOLO26ONNXDetector(model_path, provider="CPUExecutionProvider")
        dets = detector.detect(frame, conf_thres=0.25)
        self.assertEqual(dets.ndim, 2)
        self.assertEqual(dets.shape[1], 6)
        self.assertGreater(len(dets), 0)


if __name__ == "__main__":
    unittest.main()
