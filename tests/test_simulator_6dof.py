import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = ROOT.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from bench_video_tracking import run_video_bench
from guidance_pipeline.simulator_6dof import (
    STANDARD_CAM_TO_BODY,
    ObstaclePillar,
    Quadrotor6DoF,
    SensorLatencyBuffer,
    SyntheticWorldRenderer,
)
from run_6dof_visual_sim import run_6dof_scenario


class TestSimulator6DoFAndBench(unittest.TestCase):
    def test_quadrotor_hover_and_so3_invariants(self):
        drone = Quadrotor6DoF(mass_kg=1.2, pos=[0.0, 0.0, 10.0], vel=[0.0, 0.0, 0.0])
        for _ in range(50):
            drone.step(thrust_des=1.2 * 9.81, omega_des_body=[0.0, 0.0, 0.0], dt=0.02)
        np.testing.assert_allclose(drone.pos, np.array([0.0, 0.0, 10.0]), atol=1e-4)

        # Rotate aggressively and verify R remains in SO(3)
        for _ in range(40):
            drone.step(thrust_des=15.0, omega_des_body=[1.5, -0.8, 2.2], dt=0.02)
        np.testing.assert_allclose(drone.rot.T @ drone.rot, np.eye(3), atol=1e-10)
        self.assertAlmostEqual(float(np.linalg.det(drone.rot)), 1.0, places=10)

    def test_renderer_occlusion_and_latency_buffer(self):
        renderer = SyntheticWorldRenderer(cam_to_body_rot=STANDARD_CAM_TO_BODY, seed=1)
        pillar = ObstaclePillar(x=15.0, y=0.0, radius=1.0, z_min=0.0, z_max=30.0)

        # Target directly behind pillar -> occluded
        _, dets_occ, occ = renderer.render_and_detect(
            self_pos=np.array([0.0, 0.0, 15.0]),
            self_rot=np.eye(3),
            target_pos=np.array([30.0, 0.0, 15.0]),
            obstacles=[pillar],
        )
        self.assertTrue(occ)
        self.assertEqual(len(dets_occ), 0)

        # Target clear to the side -> detected
        _, dets_clr, clr = renderer.render_and_detect(
            self_pos=np.array([0.0, 0.0, 15.0]),
            self_rot=np.eye(3),
            target_pos=np.array([30.0, 5.0, 15.0]),
            obstacles=[pillar],
        )
        self.assertFalse(clr)
        self.assertEqual(dets_clr.shape, (1, 6))

        buf = SensorLatencyBuffer(latency_steps=2)
        dummy_img = np.zeros((10, 10, 3), dtype=np.uint8)
        _, out0 = buf.push_and_pop(dummy_img, np.array([[1.0, 2.0, 3.0, 4.0, 0.9, 0.0]]))
        _, out1 = buf.push_and_pop(dummy_img, np.array([[5.0, 6.0, 3.0, 4.0, 0.9, 0.0]]))
        _, out2 = buf.push_and_pop(dummy_img, np.empty((0, 6)))
        self.assertEqual(len(out0), 0)
        self.assertEqual(len(out1), 0)
        self.assertEqual(len(out2), 1)
        self.assertAlmostEqual(float(out2[0, 0]), 1.0)

    def test_6dof_visual_pursuit_occlusion_and_avoidance(self):
        res_occ = run_6dof_scenario(scenario="pursuit_occlusion", save_video=False)
        self.assertGreater(res_occ.occluded_frames, 5)
        self.assertTrue(res_occ.reacquired_after_occlusion)
        self.assertLess(res_occ.min_target_dist, 1.7)
        self.assertGreater(res_occ.min_obstacle_dist, 0.2)

        res_avoid = run_6dof_scenario(scenario="obstacle_avoidance", save_video=False)
        self.assertGreater(res_avoid.min_obstacle_dist, 0.05)
        self.assertLess(res_avoid.min_target_dist, 1.7)

    def test_real_video_onnx_bench_pipeline(self):
        model_path = REPO_ROOT / "tools" / "models" / "yolo26n.onnx"
        video_path = REPO_ROOT / "tools" / "models" / "bottles.mp4"
        if not (model_path.exists() and video_path.exists()):
            self.skipTest("Repo ONNX model or sample video not present")

        summary = run_video_bench(
            video_path=video_path,
            model_path=model_path,
            max_frames=10,
            save_video=False,
        )
        self.assertEqual(summary.frames_processed, 10)
        self.assertGreater(summary.total_detections, 0)
        self.assertGreater(len(summary.unique_track_ids), 0)


if __name__ == "__main__":
    unittest.main()
