import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from demo_simulation import project_world_to_pixel
from guidance_pipeline import AutonomousGuidancePipeline


class TestPipelineEndToEnd(unittest.TestCase):
    def test_closed_loop_pursuit_with_occlusion_and_obstacle(self):
        dt = 0.02
        cam_to_body = np.array(
            [
                [0.0, 0.0, 1.0],
                [-1.0, 0.0, 0.0],
                [0.0, -1.0, 0.0],
            ],
            dtype=np.float64,
        )
        pipeline = AutonomousGuidancePipeline(
            cam_to_body_rot=cam_to_body,
            nav_constant=4.5,
            max_accel=20.0,
            use_gmc=False,
        )

        self_pos = np.array([0.0, 0.0, 15.0], dtype=np.float64)
        self_vel = np.array([18.0, 0.0, 0.0], dtype=np.float64)
        self_rot = np.eye(3, dtype=np.float64)

        target_pos = np.array([40.0, 5.0, 17.0], dtype=np.float64)
        target_vel = np.array([4.0, 2.5, 0.0], dtype=np.float64)
        target_acc = np.array([0.0, 0.5, 0.0], dtype=np.float64)

        min_dist = float("inf")
        saw_occlusion = False
        reacquired_after_occlusion = False

        for step in range(180):
            target_vel = target_vel + target_acc * dt
            target_pos = target_pos + target_vel * dt

            raw_output = np.zeros((1, 6, 10), dtype=np.float64)
            if not (45 <= step < 55):
                box = project_world_to_pixel(target_pos, self_pos, self_rot, cam_to_body)
                if box is not None:
                    raw_output[0, :4, 0] = box
                    raw_output[0, 4, 0] = 0.9
                    raw_output[0, 5, 0] = 0.05

            out = pipeline.step_from_raw_yolo(
                raw_yolo_output=raw_output,
                self_pos=self_pos,
                self_vel=self_vel,
                self_rot=self_rot,
                dt=dt,
                target_accel_est=target_acc,
            )
            if out.target_occluded:
                saw_occlusion = True
            elif step >= 55 and out.target_track_id == 1:
                reacquired_after_occlusion = True

            self_vel = self_vel + out.a_cmd * dt
            self_pos = self_pos + self_vel * dt
            speed = float(np.linalg.norm(self_vel))
            x_b = self_vel / max(speed, 1e-6)
            y_b = np.cross(np.array([0.0, 0.0, 1.0]), x_b)
            y_b /= max(float(np.linalg.norm(y_b)), 1e-6)
            z_b = np.cross(x_b, y_b)
            self_rot = np.column_stack((x_b, y_b, z_b))

            min_dist = min(min_dist, float(np.linalg.norm(target_pos - self_pos)))
            if min_dist < 1.5:
                break

        self.assertTrue(saw_occlusion)
        self.assertTrue(reacquired_after_occlusion)
        self.assertLess(min_dist, 1.6)


if __name__ == "__main__":
    unittest.main()
