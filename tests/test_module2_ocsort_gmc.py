import itertools
import sys
import unittest
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from guidance_pipeline.module2_ocsort_gmc import (
    KalmanOCSORTTrack,
    MaskedGMCProcessor,
    OCSORTTracker,
    hungarian_linear_sum_assignment,
)


class TestModule2OCSORTGMC(unittest.TestCase):
    def test_hungarian_matches_bruteforce_on_rectangular_and_negative_costs(self):
        rng = np.random.default_rng(12)
        for shape in [(4, 4), (3, 6), (6, 3)]:
            cost = rng.uniform(-1.0, 2.0, size=shape)
            r_ind, c_ind = hungarian_linear_sum_assignment(cost)
            self.assertEqual(len(r_ind), min(shape))
            self.assertEqual(len(c_ind), min(shape))
            solved_cost = float(cost[r_ind, c_ind].sum())

            # Brute-force optimum
            n, m = shape
            best = float("inf")
            if n <= m:
                for perm in itertools.permutations(range(m), n):
                    val = sum(cost[i, perm[i]] for i in range(n))
                    best = min(best, val)
            else:
                for perm in itertools.permutations(range(n), m):
                    val = sum(cost[perm[j], j] for j in range(m))
                    best = min(best, val)
            self.assertAlmostEqual(solved_cost, best, places=8)

    def test_masked_gmc_ignores_moving_foreground_box(self):
        rng = np.random.default_rng(99)
        h, w = 240, 320
        bg = np.zeros((h, w, 3), dtype=np.uint8)
        # Draw crisp textured corners across the background
        for _ in range(120):
            x, y = int(rng.integers(10, w - 10)), int(rng.integers(10, h - 10))
            color = tuple(int(c) for c in rng.integers(80, 255, size=3))
            cv2.rectangle(bg, (x, y), (x + 6, y + 6), color, -1)

        # Frame 1: foreground square at (160, 120)
        f1 = bg.copy()
        cv2.rectangle(f1, (130, 90), (190, 150), (0, 255, 0), -1)
        cv2.circle(f1, (160, 120), 10, (0, 0, 255), -1)

        # Frame 2: background shifts (+8, -4), while foreground shifts (-25, +20)
        true_m = np.array([[1.0, 0.0, 8.0], [0.0, 1.0, -4.0]], dtype=np.float32)
        bg2 = cv2.warpAffine(bg, true_m, (w, h))
        f2 = bg2.copy()
        cv2.rectangle(f2, (105, 110), (165, 170), (0, 255, 0), -1)
        cv2.circle(f2, (135, 140), 10, (0, 0, 255), -1)

        gmc = MaskedGMCProcessor()
        gmc.compute_affine(f1, exclude_boxes_xywh=np.array([[160.0, 120.0, 60.0, 60.0]]))
        est_affine = gmc.compute_affine(f2, exclude_boxes_xywh=np.array([[135.0, 140.0, 60.0, 60.0]]))

        self.assertAlmostEqual(est_affine[0, 2], 8.0, delta=1.5)
        self.assertAlmostEqual(est_affine[1, 2], -4.0, delta=1.5)

    def test_kalman_gmc_covariance_and_oru_recovery(self):
        trk = KalmanOCSORTTrack(track_id=1, init_xywh=[100.0, 100.0, 40.0, 50.0], frame_idx=0)
        # Frames 1..4: steady motion (+6, +2) per frame
        for f in range(1, 5):
            trk.predict()
            trk.update_with_oru(f, [100.0 + 6.0 * f, 100.0 + 2.0 * f, 40.0, 50.0])

        # Verify OCM unit direction
        ocm_dir = trk.get_ocm_direction(delta_t=3)
        expected_dir = np.array([6.0, 2.0]) / np.hypot(6.0, 2.0)
        self.assertIsNotNone(ocm_dir)
        np.testing.assert_allclose(ocm_dir, expected_dir, atol=1e-5)

        # Verify GMC rotates covariance cleanly and preserves symmetry
        theta = np.deg2rad(15.0)
        affine = np.array(
            [
                [np.cos(theta), -np.sin(theta), 3.0],
                [np.sin(theta), np.cos(theta), -2.0],
                [0.0, 0.0, 1.0],
            ]
        )
        trk.apply_gmc(affine)
        np.testing.assert_allclose(trk.P, trk.P.T, atol=1e-10)

        # Reset clean track for ORU occlusion test (frames 5..9 missing, reappears at 10)
        trk2 = KalmanOCSORTTrack(track_id=2, init_xywh=[100.0, 100.0, 40.0, 50.0], frame_idx=0)
        for f in range(1, 5):
            trk2.predict()
            trk2.update_with_oru(f, [100.0 + 6.0 * f, 100.0 + 2.0 * f, 40.0, 50.0])

        for _ in range(5, 10):
            trk2.predict()
        # Re-observed at frame 10 with true constant velocity position
        trk2.update_with_oru(10, [100.0 + 60.0, 100.0 + 20.0, 40.0, 50.0])
        box = trk2.get_xywh()
        self.assertAlmostEqual(box[0], 160.0, delta=2.0)
        self.assertAlmostEqual(box[1], 120.0, delta=2.0)
        self.assertAlmostEqual(trk2.x[4], 6.0, delta=1.0)
        self.assertAlmostEqual(trk2.x[5], 2.0, delta=1.0)

    def test_ocsort_tracker_maintains_id_across_occlusion(self):
        tracker = OCSORTTracker(iou_threshold=0.15, max_age=15, use_gmc=False)
        ids = []
        for f in range(20):
            if 8 <= f <= 11:
                dets = np.empty((0, 6), dtype=np.float64)
            else:
                dets = np.array([[100.0 + 5.0 * f, 200.0, 40.0, 40.0, 0.9, 0.0]], dtype=np.float64)
            tracks = tracker.update(dets)
            if len(tracks) > 0:
                ids.append(int(tracks[0, 4]))
        self.assertGreater(len(ids), 10)
        self.assertEqual(len(set(ids)), 1)


if __name__ == "__main__":
    unittest.main()
