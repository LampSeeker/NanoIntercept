import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from guidance_pipeline.module3_inekf_kalmannet import skew
from guidance_pipeline.module4_guidance_3d import GuidanceController3D, vee_map


class TestModule4Guidance3D(unittest.TestCase):
    def test_vee_map_inverse_of_skew(self):
        v = np.array([1.2, -3.4, 5.6])
        np.testing.assert_allclose(vee_map(skew(v)), v, atol=1e-12)

    def test_collision_course_produces_zero_los_rate_and_accel(self):
        ctrl = GuidanceController3D(nav_constant=4.0, max_accel=15.0)
        a_cmd, omega_los, v_c = ctrl.compute_pursuit_accel(
            self_pos=[0.0, 0.0, 10.0],
            self_vel=[20.0, 0.0, 0.0],
            target_pos=[50.0, 0.0, 10.0],
            target_vel=[5.0, 0.0, 0.0],
        )
        self.assertAlmostEqual(v_c, 15.0, places=6)
        np.testing.assert_allclose(omega_los, np.zeros(3), atol=1e-9)
        np.testing.assert_allclose(a_cmd, np.zeros(3), atol=1e-9)

    def test_apn_and_saturation_clipping(self):
        ctrl = GuidanceController3D(nav_constant=4.0, max_accel=12.0)
        a_png, _, _ = ctrl.compute_pursuit_accel(
            self_pos=[0.0, 0.0, 15.0],
            self_vel=[15.0, 0.0, 0.0],
            target_pos=[40.0, 5.0, 18.0],
            target_vel=[0.0, 27.8, 0.0],
            target_accel=None,
        )
        a_apn, _, _ = ctrl.compute_pursuit_accel(
            self_pos=[0.0, 0.0, 15.0],
            self_vel=[15.0, 0.0, 0.0],
            target_pos=[40.0, 5.0, 18.0],
            target_vel=[0.0, 27.8, 0.0],
            target_accel=[0.0, 2.5, 0.0],
        )
        self.assertLessEqual(float(np.linalg.norm(a_png)), 12.0 + 1e-9)
        self.assertLessEqual(float(np.linalg.norm(a_apn)), 12.0 + 1e-9)
        self.assertFalse(np.allclose(a_png, a_apn))

    def test_range_free_los_rate_cancels_ego_rotation(self):
        # Stationary target on +X axis, ego vehicle only rotating around Z at omega_z
        # Apparent bearing in camera rotates at -omega_self x b_w, so inertial LOS rate == 0
        b_w = np.array([1.0, 0.0, 0.0])
        omega_self = np.array([0.0, 0.0, 1.5])
        apparent_rate = -np.cross(omega_self, b_w)
        omega_los = GuidanceController3D.compute_range_free_los_rate(b_w, apparent_rate, omega_self)
        np.testing.assert_allclose(omega_los, np.zeros(3), atol=1e-12)

    def test_collision_avoidance_zem(self):
        ctrl = GuidanceController3D(max_accel=15.0)
        # Head-on collision course: ZEM ~ 0 -> finite non-zero lateral avoidance
        a_headon = ctrl.compute_collision_avoidance_accel(
            self_pos=[0.0, 0.0, 10.0],
            self_vel=[15.0, 0.0, 0.0],
            obs_pos=[20.0, 0.0, 10.0],
            obs_vel=[-15.0, 0.0, 0.0],
            safe_radius=3.0,
        )
        self.assertGreater(float(np.linalg.norm(a_headon)), 0.1)
        self.assertLessEqual(float(np.linalg.norm(a_headon)), 15.0 + 1e-9)

        # Obstacle slightly to +Y (left) -> avoidance acceleration must push -Y (right, away)
        a_offset = ctrl.compute_collision_avoidance_accel(
            self_pos=[0.0, 0.0, 10.0],
            self_vel=[15.0, 0.0, 0.0],
            obs_pos=[20.0, 0.5, 10.0],
            obs_vel=[0.0, 0.0, 0.0],
            safe_radius=3.0,
        )
        self.assertLess(a_offset[1], -0.5)

        # Safe offset (ZEM = 10m > 3m) -> zero avoidance
        a_safe = ctrl.compute_collision_avoidance_accel(
            self_pos=[0.0, 0.0, 10.0],
            self_vel=[15.0, 0.0, 0.0],
            obs_pos=[20.0, 10.0, 10.0],
            obs_vel=[-15.0, 0.0, 0.0],
            safe_radius=3.0,
        )
        np.testing.assert_allclose(a_safe, np.zeros(3), atol=1e-9)

    def test_attitude_rates_hover_and_sign(self):
        ctrl = GuidanceController3D(mass_kg=1.2, attitude_kp=6.0)
        thrust, omega_des, r_des = ctrl.accel_to_attitude_rates(
            a_cmd=[0.0, 0.0, 0.0],
            self_rot_world=np.eye(3),
            target_los_vec=[10.0, 0.0, 0.0],
        )
        self.assertAlmostEqual(thrust, 1.2 * 9.81, places=5)
        np.testing.assert_allclose(omega_des, np.zeros(3), atol=1e-9)
        np.testing.assert_allclose(r_des.T @ r_des, np.eye(3), atol=1e-12)
        self.assertAlmostEqual(float(np.linalg.det(r_des)), 1.0, places=12)

        # Rightward acceleration (+Y in FLU? wait: -Y is right, +Y is left) should roll left (+X or -X)
        # Check that commanding +Y accel tilts z_b_des toward +Y, and omega_des rotates z_b toward z_b_des
        _, omega_tilt, r_tilt = ctrl.accel_to_attitude_rates(
            a_cmd=[0.0, 5.0, 0.0],
            self_rot_world=np.eye(3),
            target_los_vec=[10.0, 0.0, 0.0],
        )
        self.assertGreater(r_tilt[1, 2], 0.3)
        self.assertLess(omega_tilt[0], -0.5)  # Negative roll around +X tilts +Z toward +Y


if __name__ == "__main__":
    unittest.main()
