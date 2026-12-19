import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from guidance_pipeline.module3_inekf_kalmannet import (
    KalmanNetGainEstimatorNumpy,
    TargetInEKF,
    compensate_shutter_imu_rotation,
    exp_se23,
    log_se23,
    skew,
)


def _series_expm(mat: np.ndarray, order: int = 18) -> np.ndarray:
    res = np.eye(mat.shape[0], dtype=np.float64)
    term = np.eye(mat.shape[0], dtype=np.float64)
    for k in range(1, order + 1):
        term = (term @ mat) / float(k)
        res = res + term
    return res


class TestModule3InEKFKalmanNet(unittest.TestCase):
    def test_exp_and_log_se23_exactness(self):
        for xi in [
            np.array([0.0, 0.0, 0.0, 1.2, -0.5, 0.3, 4.0, -2.0, 1.5]),
            np.array([1e-9, -2e-9, 1e-9, 0.5, 0.1, -0.2, 1.0, 2.0, 3.0]),
            np.array([0.25, -0.4, 0.65, 2.5, -1.8, 0.9, -3.2, 4.1, 1.7]),
        ]:
            xi_hat = np.zeros((5, 5), dtype=np.float64)
            xi_hat[:3, :3] = skew(xi[:3])
            xi_hat[:3, 3] = xi[3:6]
            xi_hat[:3, 4] = xi[6:9]

            x_closed = exp_se23(xi)
            x_series = _series_expm(xi_hat)
            np.testing.assert_allclose(x_closed, x_series, atol=1e-11)

            # SO(3) invariants
            rot = x_closed[:3, :3]
            np.testing.assert_allclose(rot.T @ rot, np.eye(3), atol=1e-12)
            self.assertAlmostEqual(float(np.linalg.det(rot)), 1.0, places=12)

            # Logarithm inverse
            xi_rec = log_se23(x_closed)
            np.testing.assert_allclose(xi_rec, xi, atol=1e-10)

    def test_shutter_imu_compensation(self):
        r0 = np.eye(3)
        omega = np.array([0.0, 0.0, 2.0])  # 2 rad/s yaw
        dt = 0.05  # 0.1 rad
        r_aligned = compensate_shutter_imu_rotation(r0, omega_self=omega, shutter_dt=dt)
        c, s = np.cos(0.1), np.sin(0.1)
        expected = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        np.testing.assert_allclose(r_aligned, expected, atol=1e-12)

    def test_inekf_bearing_and_depth_convergence(self):
        fx, fy, cx, cy = 600.0, 600.0, 320.0, 240.0
        w_real = 0.45
        inekf = TargetInEKF(fx=fx, fy=fy, cx=cx, cy=cy, target_real_width=w_real)

        true_pos = np.array([2.0, -1.0, 20.0], dtype=np.float64)
        true_vel = np.array([3.0, -1.5, -2.0], dtype=np.float64)
        dt = 0.02
        latency = 0.04

        for step in range(40):
            t = step * dt
            self_pos = np.array([0.5 * np.sin(2.0 * t), 0.3 * t, 0.0], dtype=np.float64)
            self_rot = np.eye(3, dtype=np.float64)
            rel = true_pos - self_pos
            u = fx * (rel[0] / rel[2]) + cx
            v = fy * (rel[1] / rel[2]) + cy
            w_px = fx * w_real / rel[2]

            future_p, est_v = inekf.update(
                uv=(u, v),
                w_px=w_px,
                self_pos_world=self_pos,
                self_rot_world=self_rot,
                dt=dt,
                latency_sec=latency,
            )
            true_pos = true_pos + true_vel * dt

        expected_future = true_pos - true_vel * dt + true_vel * latency
        pos_err = float(np.linalg.norm(future_p - expected_future))
        vel_err = float(np.linalg.norm(est_v - true_vel))
        self.assertLess(pos_err, 0.5)
        self.assertLess(vel_err, 0.8)
        np.testing.assert_allclose(inekf.P, inekf.P.T, atol=1e-10)

    def test_kalmannet_gain_estimator_and_inekf_integration(self):
        for include_evol in (False, True):
            knet = KalmanNetGainEstimatorNumpy(include_state_evol=include_evol)
            k = knet.step(
                innovation=np.zeros(4),
                delta_obs=np.ones(4) * 0.1,
                prev_dx=np.zeros(9),
                prev_dx_evol=np.zeros(9),
            )
            self.assertEqual(k.shape, (9, 4))
            self.assertTrue(np.all(np.isfinite(k)))

        inekf = TargetInEKF()
        knet = KalmanNetGainEstimatorNumpy(include_state_evol=True)
        for step in range(5):
            future_p, est_v = inekf.update(
                uv=(340.0 + step * 5.0, 235.0),
                w_px=45.0 + step,
                self_pos_world=np.array([step * 0.2, 0.0, 10.0]),
                self_rot_world=np.eye(3),
                kalman_net=knet,
            )
            self.assertTrue(np.all(np.isfinite(future_p)))
            self.assertTrue(np.all(np.isfinite(est_v)))


if __name__ == "__main__":
    unittest.main()
