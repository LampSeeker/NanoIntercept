"""Phase 2 TDD verification suite for AeroKit C++20 Python bindings (`import aerokit`)."""

from __future__ import annotations

import json
import math
from pathlib import Path
import unittest

import numpy as np

import aerokit
from guidance_pipeline.module2_ocsort_gmc import OCSORTTracker
from guidance_pipeline.module3_inekf_kalmannet import TargetInEKF
from guidance_pipeline.module4_guidance_3d import GuidanceController3D


REPO_ROOT = Path(__file__).resolve().parents[1]
SENSOR_BENCH_JSON = REPO_ROOT / "web" / "sky-carrier" / "public" / "replay" / "sensor-bench.json"


class TestAeroKitCommBindings(unittest.TestCase):
    def test_constants_and_aliases_exposed(self) -> None:
        self.assertEqual(aerokit.MAX_TRACKS, 16)
        self.assertEqual(aerokit.MAX_DETECTIONS, 16)
        self.assertEqual(aerokit.VISION_MAX_PACKET_BYTES, 365)
        self.assertIn(aerokit.REAL_DTYPE, ("float32", "float64"))
        self.assertIs(aerokit.OCSORT, aerokit.OCSORTCore)
        self.assertIs(aerokit.InEKF, aerokit.TargetInEKFCore)
        self.assertIs(aerokit.OGLSingerFOV, aerokit.GuidanceController3DCore)
        self.assertIs(aerokit.UartParser, aerokit.VisionUartParser)
        self.assertIs(aerokit.Detection2D, aerokit.Detection2DCore)
        self.assertIs(aerokit.TrackOutput, aerokit.TrackOutputCore)

    def test_uart_packet_roundtrip_fragmented_and_bulk(self) -> None:
        dets = [
            aerokit.DetectionWire(320.5, 240.25, 40.0, 32.0, 0.91, 3),
            aerokit.DetectionWire(100.0, 80.5, 18.0, 22.0, 0.65, 1),
        ]
        pkt = aerokit.encode_detection_packet(42, 123456, dets)
        self.assertEqual(len(pkt), 2 + 9 + 2 * 22 + 2)

        parser = aerokit.VisionUartParser()
        got = None
        for idx, b in enumerate(pkt):
            res = parser.feed_byte(b)
            if idx < len(pkt) - 1:
                self.assertIsNone(res)
            else:
                got = res

        self.assertIsNotNone(got)
        assert got is not None
        self.assertEqual(parser.crc_errors(), 0)
        self.assertEqual(parser.length_errors(), 0)
        self.assertEqual(got.frame_id, 42)
        self.assertEqual(got.timestamp_ms, 123456)
        self.assertEqual(got.count, 2)
        self.assertEqual(len(got.detections), 2)
        self.assertAlmostEqual(got.detections[0].cx, 320.5, places=5)
        self.assertAlmostEqual(got.detections[0].cy, 240.25, places=5)
        self.assertAlmostEqual(got.detections[0].w, 40.0, places=5)
        self.assertAlmostEqual(got.detections[0].h, 32.0, places=5)
        self.assertAlmostEqual(got.detections[0].score, 0.91, places=5)
        self.assertEqual(got.detections[0].class_id, 3)
        self.assertEqual(got.detections[1].class_id, 1)

    def test_uart_zero_dets_noise_resync_and_error_recovery(self) -> None:
        empty_pkt = aerokit.encode_detection_packet(7, 99, [])
        self.assertEqual(len(empty_pkt), 13)
        self.assertEqual(
            aerokit.crc16_ccitt(empty_pkt[2:-2]),
            int.from_bytes(empty_pkt[-2:], "little"),
        )

        valid_pkt = aerokit.encode_detection_packet(
            100, 200, [aerokit.DetectionWire(10.0, 20.0, 5.0, 6.0, 0.77, 2)]
        )
        corrupted_crc = bytearray(valid_pkt)
        corrupted_crc[12] ^= 0x01

        bad_len_hdr = bytes([0xAA, 0x55, 1, 0, 0, 0, 2, 0, 0, 0, 17])
        noise = bytes([0x12, 0xFF, 0xAA, 0x11, 0xAA])

        parser = aerokit.VisionUartParser()
        stream = noise + empty_pkt + bytes(corrupted_crc) + bad_len_hdr + valid_pkt
        frames = parser.feed_bytes(stream)

        self.assertEqual(len(frames), 2)
        self.assertEqual(frames[0].frame_id, 7)
        self.assertEqual(frames[0].count, 0)
        self.assertEqual(frames[1].frame_id, 100)
        self.assertEqual(frames[1].detections[0].class_id, 2)
        self.assertEqual(parser.crc_errors(), 1)
        self.assertEqual(parser.length_errors(), 1)

        # Feed half a packet, reset the RX state machine, and verify cumulative counters persist
        # while the next full packet parses cleanly without spurious CRC/length errors.
        self.assertEqual(parser.feed_bytes(valid_pkt[:6]), [])
        parser.reset()
        self.assertEqual(parser.crc_errors(), 1)
        self.assertEqual(parser.length_errors(), 1)
        resumed = parser.feed_bytes(valid_pkt)
        self.assertEqual(len(resumed), 1)
        self.assertEqual(resumed[0].frame_id, 100)
        self.assertEqual(parser.crc_errors(), 1)
        self.assertEqual(parser.length_errors(), 1)

        with self.assertRaises(ValueError):
            aerokit.encode_detection_packet(
                1, 1, [aerokit.DetectionWire() for _ in range(aerokit.MAX_DETECTIONS + 1)]
            )
        for bad_byte in (-1, 256):
            with self.assertRaises(ValueError):
                parser.feed_byte(bad_byte)


class TestAeroKitTrackingBindings(unittest.TestCase):
    def test_ocsort_multi_target_gmc_oru_and_pool_bounds(self) -> None:
        tracker = aerokit.OCSORTCore(0.2, 0.2, 30, 1)
        self.assertEqual(tracker.active_track_count(), 0)

        # Empty input & 1D array handling
        self.assertEqual(tracker.update([]), [])
        empty_arr = tracker.update_array(np.empty((0, 6), dtype=np.float64))
        self.assertEqual(empty_arr.shape, (0, 7))

        with self.assertRaises(ValueError):
            tracker.update_array(np.zeros((2, 3), dtype=np.float64))

        # External GMC affine preservation
        tracker.reset()
        out0 = tracker.update([aerokit.Detection2DCore(200.0, 150.0, 30.0, 30.0, 0.9, 0)])
        self.assertEqual(len(out0), 1)
        orig_id = out0[0].track_id

        affine = np.array([[1.0, 0.0, 15.0], [0.0, 1.0, -10.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        out1 = tracker.update([aerokit.Detection2DCore(215.0, 140.0, 30.0, 30.0, 0.9, 0)], affine)
        self.assertEqual(len(out1), 1)
        self.assertEqual(out1[0].track_id, orig_id)

        # Oversized detection batch (> 16) safely clamps to MAX_TRACKS (16)
        tracker.reset()
        many = [aerokit.Detection2DCore(20.0 + i * 40.0, 100.0, 20.0, 20.0, 0.9, 0) for i in range(21)]
        saturated = tracker.update(many)
        self.assertEqual(len(saturated), aerokit.MAX_TRACKS)
        self.assertEqual(tracker.active_track_count(), aerokit.MAX_TRACKS)

    def test_ocsort_parity_against_python_reference(self) -> None:
        cpp_trk = aerokit.OCSORTCore(0.2, 0.2, 30, 1)
        py_trk = OCSORTTracker(iou_threshold=0.2, lambda_ocm=0.2, max_age=30, min_hits=1, use_gmc=False)

        for f in range(22):
            if 10 <= f <= 12:
                dets = np.empty((0, 6), dtype=np.float64)
            else:
                dets = np.array(
                    [
                        [100.0 + f * 3.0, 120.0 + f * 1.5, 30.0, 28.0, 0.92, 0.0],
                        [420.0 - f * 2.5, 220.0 - f * 1.0, 34.0, 34.0, 0.86, 1.0],
                    ],
                    dtype=np.float64,
                )
            cpp_out = cpp_trk.update_array(dets)
            py_out = py_trk.update(dets, frame_bgr=None)

            self.assertEqual(cpp_out.shape, py_out.shape)
            if len(cpp_out) > 0:
                cpp_sorted = cpp_out[np.argsort(cpp_out[:, 4])]
                py_sorted = py_out[np.argsort(py_out[:, 4])]
                np.testing.assert_array_equal(cpp_sorted[:, 4], py_sorted[:, 4])
                np.testing.assert_array_equal(cpp_sorted[:, 6], py_sorted[:, 6])
                np.testing.assert_allclose(cpp_sorted[:, :4], py_sorted[:, :4], atol=1e-2, rtol=1e-4)
                np.testing.assert_allclose(cpp_sorted[:, 5], py_sorted[:, 5], atol=1e-5)


class TestAeroKitEstimationBindings(unittest.TestCase):
    def test_inekf_bearing_shutter_and_trajectory_parity(self) -> None:
        r_cb = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]], dtype=np.float64)
        cpp_ekf = aerokit.TargetInEKFCore(600.0, 600.0, 320.0, 240.0, 0.45, r_cb)
        py_ekf = TargetInEKF(600.0, 600.0, 320.0, 240.0, 0.45, cam_to_body_rot=r_cb)

        r_self = np.eye(3, dtype=np.float64)
        omega = np.array([0.05, -0.08, 0.12], dtype=np.float64)
        b_cpp, d_cpp = cpp_ekf.pixel_to_world_bearing_and_depth([355.0, 210.0], 24.0, r_self, omega, 0.012)
        b_py, d_py = py_ekf.pixel_to_world_bearing_and_depth([355.0, 210.0], 24.0, r_self, omega, 0.012)
        np.testing.assert_allclose(b_cpp, b_py, atol=1e-5)
        self.assertAlmostEqual(d_cpp, d_py, places=4)

        # 50-step constant-velocity trajectory parity (identity camera-to-body)
        cpp_ekf2 = aerokit.TargetInEKFCore(600.0, 600.0, 320.0, 240.0, 0.45)
        py_ekf2 = TargetInEKF(600.0, 600.0, 320.0, 240.0, 0.45)
        p0 = np.array([2.0, -1.0, 18.0], dtype=np.float64)
        vel_true = np.array([1.5, -0.5, 0.2], dtype=np.float64)
        acc_est = np.array([0.2, -0.1, 0.05], dtype=np.float64)
        dt = 0.05

        for k in range(50):
            pt = p0 + vel_true * (dt * k)
            uv = [320.0 + 600.0 * pt[0] / pt[2], 240.0 + 600.0 * pt[1] / pt[2]]
            w_px = 600.0 * 0.45 / pt[2]
            f_cpp, v_cpp = cpp_ekf2.update(
                uv, w_px, np.zeros(3), r_self, dt, 0.035, omega, 0.005, acc_est
            )
            f_py, v_py = py_ekf2.update(
                uv, w_px, np.zeros(3), r_self, dt, 0.035, omega, 0.005, acc_est
            )
            np.testing.assert_allclose(f_cpp, f_py, atol=2e-4, rtol=1e-4)
            np.testing.assert_allclose(v_cpp, v_py, atol=2e-4, rtol=1e-4)

        # Zero width safety
        cpp_ekf2.reset()
        pos0, vel0 = cpp_ekf2.update([320.0, 240.0], 0.0, np.zeros(3), r_self, 0.02, 0.035)
        self.assertTrue(np.all(np.isfinite(pos0)))
        self.assertTrue(np.all(np.isfinite(vel0)))


class TestAeroKitGuidanceBindings(unittest.TestCase):
    def test_png_apn_zem_attitude_parity_with_python_reference(self) -> None:
        cpp_ctrl = aerokit.GuidanceController3DCore(4.0, 15.0, 1.2, 6.0, 3.0, -6.0)
        py_ctrl = GuidanceController3D(4.0, 15.0, 1.2, 6.0)

        p_self = [0.0, 0.0, 0.0]
        v_self = [10.0, 1.0, 0.0]
        p_tgt = [45.0, 6.0, 3.0]
        v_tgt = [-5.0, 2.5, -0.5]
        a_tgt = [1.5, -2.0, 0.8]

        for cpp_mode, py_mode in (
            (aerokit.GuidanceMode.VectorPNG, "vector_png"),
            (aerokit.GuidanceMode.TPNG, "tpng"),
        ):
            res_cpp = cpp_ctrl.compute_pursuit_accel(p_self, v_self, p_tgt, v_tgt, a_tgt, cpp_mode)
            a_py, w_py, vc_py = py_ctrl.compute_pursuit_accel(p_self, v_self, p_tgt, v_tgt, a_tgt, py_mode)
            np.testing.assert_allclose(res_cpp.a_cmd, a_py, atol=1e-5)
            np.testing.assert_allclose(res_cpp.omega_los, w_py, atol=1e-6)
            self.assertAlmostEqual(res_cpp.v_closing, vc_py, places=5)

        # Range-free LOS & pursuit
        bw = [0.8, 0.2, 0.5656854]
        bdot = [-0.03, 0.05, 0.01]
        w_self = [0.1, -0.2, 0.05]
        np.testing.assert_allclose(
            aerokit.GuidanceController3DCore.compute_range_free_los_rate(bw, bdot, w_self),
            GuidanceController3D.compute_range_free_los_rate(bw, bdot, w_self),
            atol=1e-5,
        )
        rf_cpp = cpp_ctrl.compute_range_free_pursuit_accel(bw, bdot, w_self, v_self, 28.0)
        rf_a_py, rf_w_py = py_ctrl.compute_range_free_pursuit_accel(bw, bdot, w_self, v_self, 28.0)
        np.testing.assert_allclose(rf_cpp.a_cmd, rf_a_py, atol=1e-5)
        np.testing.assert_allclose(rf_cpp.omega_los, rf_w_py, atol=1e-5)

        # ZEM obstacle avoidance
        zem_cpp = cpp_ctrl.compute_collision_avoidance_accel(p_self, v_self, [18.0, 0.8, 0.0], [0.0, 0.0, 0.0], 3.0)
        zem_py = py_ctrl.compute_collision_avoidance_accel(p_self, v_self, [18.0, 0.8, 0.0], [0.0, 0.0, 0.0], 3.0)
        np.testing.assert_allclose(zem_cpp, zem_py, atol=1e-4)

        # SO(3) attitude conversion (with vertical accel above min_vertical_accel=-6.0)
        att_cpp = cpp_ctrl.accel_to_attitude_rates(res_cpp.a_cmd, np.eye(3), [45.0, 6.0, 3.0])
        th_py, wd_py, rd_py = py_ctrl.accel_to_attitude_rates(res_cpp.a_cmd, np.eye(3), [45.0, 6.0, 3.0])
        self.assertAlmostEqual(att_cpp.thrust_des, th_py, places=4)
        np.testing.assert_allclose(att_cpp.omega_des, wd_py, atol=1e-5)
        np.testing.assert_allclose(att_cpp.r_des, rd_py, atol=1e-5)

    def test_ogl_singer_fov_propagation_guards_and_rl(self) -> None:
        p = np.array([10.0, 2.0, -5.0])
        v = np.array([20.0, -4.0, 3.0])
        a = np.array([2.0, 6.0, -4.0])
        st = aerokit.propagate_target_state(p, v, a, 0.033)
        np.testing.assert_allclose(st.pos, p + v * 0.033 + 0.5 * a * (0.033**2), atol=1e-5)
        np.testing.assert_allclose(st.vel, v + a * 0.033, atol=1e-5)
        np.testing.assert_allclose(st.accel, a, atol=1e-6)

        st_clamped = aerokit.propagate_target_state(p, v, a, 5.0, 0.20)
        np.testing.assert_allclose(st_clamped.pos, p + v * 0.20 + 0.5 * a * (0.20**2), atol=1e-5)
        st_neg = aerokit.propagate_target_state(p, v, None, -1.0)
        np.testing.assert_allclose(st_neg.pos, p, atol=1e-6)
        np.testing.assert_allclose(st_neg.accel, np.zeros(3), atol=1e-6)

        a_max = 14.0 * 9.81
        ctrl = aerokit.GuidanceController3DCore(4.2, a_max, 1.2, 6.0, 0.25, -6.0)
        params = aerokit.OglSingerFovParams()
        params.singer_tau_m = 0.10
        ctrl.set_ogl_params(params)
        self.assertAlmostEqual(ctrl.ogl_params().singer_tau_m, 0.10, places=5)

        pr_fast = ctrl.compute_pursuit_accel(
            [0.0, 0.0, 0.0],
            [0.0, 0.0, -60.0],
            [0.0, 0.0, -45.0],
            [0.0, 0.0, 30.0],
            [30.0, 0.0, 0.0],
            aerokit.GuidanceMode.OglSingerFov,
        )
        params.singer_tau_m = 2.0
        ctrl.set_ogl_params(params)
        pr_slow = ctrl.compute_pursuit_accel(
            [0.0, 0.0, 0.0],
            [0.0, 0.0, -60.0],
            [0.0, 0.0, -45.0],
            [0.0, 0.0, 30.0],
            [30.0, 0.0, 0.0],
            aerokit.GuidanceMode.OglSingerFov,
        )
        self.assertGreater(float(pr_slow.a_cmd[0]), float(pr_fast.a_cmd[0]) + 1.0)

        # FOV deadzone, edge barrier, and 180-deg collinear singularity guard
        u_cam = [0.0, 0.0, -1.0]
        th_in = math.radians(60.0)
        self.assertLess(
            float(np.linalg.norm(ctrl.apply_fov_barrier([0.0, 0.0, 0.0], [math.sin(th_in), 0.0, -math.cos(th_in)], u_cam))),
            1e-6,
        )
        th_out = math.radians(76.0)
        pulled = ctrl.apply_fov_barrier([0.0, 0.0, 0.0], [math.sin(th_out), 0.0, -math.cos(th_out)], u_cam)
        self.assertGreater(float(pulled[0]), 10.0)

        collinear = ctrl.apply_fov_barrier([3.0, -2.0, 0.0], [0.0, 0.0, 1.0], u_cam)
        np.testing.assert_allclose(collinear, [3.0, -2.0, 0.0], atol=1e-5)

        # OGL-RL mode finite & bounded
        pr_rl = ctrl.compute_pursuit_accel(
            [0.0, 12.0, 0.0],
            [2.0, 4.0, -59.8],
            [4.5, 18.0, -28.0],
            [-14.0, 5.0, 28.0],
            [22.0, -12.0, 3.0],
            aerokit.GuidanceMode.OglSingerFovRL,
            [10.0, -8.0, 0.0],
            None,
        )
        self.assertTrue(np.all(np.isfinite(pr_rl.a_cmd)))
        self.assertLessEqual(float(np.linalg.norm(pr_rl.a_cmd)), a_max + 1e-3)

        # Invalid mode & malformed vector boundary checks (including 256 wrap-around and -1)
        for bad_mode in (99, 256, -1):
            status, _ = ctrl.try_compute_pursuit_accel(
                [0.0, 0.0, 0.0], [5.0, 0.0, 0.0], [20.0, 0.0, 0.0], [0.0, 0.0, 0.0], None, bad_mode
            )
            self.assertEqual(status, aerokit.GuidanceStatus.InvalidMode)
            with self.assertRaises(ValueError):
                ctrl.compute_pursuit_accel(
                    [0.0, 0.0, 0.0], [5.0, 0.0, 0.0], [20.0, 0.0, 0.0], [0.0, 0.0, 0.0], None, bad_mode
                )
        with self.assertRaises(TypeError):
            ctrl.clip_accel(5.0)  # type: ignore[arg-type]

    def test_cpp_fixture_exact_parity_vectors(self) -> None:
        # 1. Exact 30-frame PARITY fixture from tests/test_guidance_core.cpp
        ekf = aerokit.TargetInEKFCore(600.0, 600.0, 320.0, 240.0, 0.45)
        ctrl = aerokit.GuidanceController3DCore()
        p_true0 = np.array([2.0, -1.0, 20.0], dtype=np.float32)
        v_true = np.array([1.2, -0.4, 0.1], dtype=np.float32)
        dt = np.float32(0.05)
        est_pos = np.zeros(3, dtype=np.float32)
        est_vel = np.zeros(3, dtype=np.float32)
        eye3 = np.eye(3, dtype=np.float32)

        for k in range(30):
            pt = p_true0 + v_true * (dt * np.float32(k))
            uv = [
                float(np.float32(320.0) + np.float32(600.0) * pt[0] / pt[2]),
                float(np.float32(240.0) + np.float32(600.0) * pt[1] / pt[2]),
            ]
            w_px = float(np.float32(600.0) * np.float32(0.45) / pt[2])
            est_pos, est_vel = ekf.update(uv, w_px, [0.0, 0.0, 0.0], eye3, float(dt), float(np.float32(0.035)))

        pr = ctrl.compute_pursuit_accel(
            [0.0, 0.0, 0.0], [10.0, 0.0, 0.0], est_pos, est_vel, None, aerokit.GuidanceMode.VectorPNG
        )
        np.testing.assert_allclose(est_pos, [3.672428, -1.551034, 19.756083], atol=2e-6)
        np.testing.assert_allclose(pr.a_cmd, [0.000000, -0.250560, 2.903004], atol=2e-6)

        # 2. Exact OGL_XVAL1..3 cross-validation fixtures from tests/test_guidance_core.cpp
        a_max = float(np.float32(14.0 * 9.81))
        ogl_ctrl = aerokit.GuidanceController3DCore(4.2, a_max, 1.2, 6.0, 0.25, -6.0)
        ogl_ctrl.set_ogl_params(aerokit.OglSingerFovParams())

        prop1 = aerokit.propagate_target_state(
            [4.5, 18.0, -28.0], [-14.0, 5.0, 28.0], [22.0, -12.0, 3.0], float(np.float32(0.033))
        )
        pr1 = ogl_ctrl.compute_pursuit_accel(
            [0.0, 12.0, 0.0],
            [2.0, 4.0, -59.8],
            prop1.pos,
            prop1.vel,
            prop1.accel,
            aerokit.GuidanceMode.OglSingerFov,
            [10.0, -8.0, 0.0],
            None,
        )
        np.testing.assert_allclose(pr1.a_cmd, [-9.8566284, 136.7019806, 8.8142910], atol=1e-5)

        pr2 = ogl_ctrl.compute_pursuit_accel(
            [0.0, 0.0, 0.0],
            [0.0, 0.0, -60.0],
            [14.4888874, 0.0, -3.8822857],
            [12.0, -3.0, 10.0],
            [-8.0, 5.0, 0.0],
            aerokit.GuidanceMode.OglSingerFov,
            [-25.0, 4.0, 0.0],
            [0.0, 0.0, -1.0],
        )
        np.testing.assert_allclose(pr2.a_cmd, [137.3332977, -1.3563036, 0.0], atol=1e-5)

        pr3 = ogl_ctrl.compute_pursuit_accel(
            [0.0, 0.0, 0.0],
            [0.0, 0.0, -60.0],
            [0.0, 0.0, 10.0],
            [0.0, 0.0, -10.0],
            None,
            aerokit.GuidanceMode.OglSingerFov,
            None,
            [0.0, 0.0, -1.0],
        )
        np.testing.assert_allclose(pr3.a_cmd, [0.0, 0.0, 0.0], atol=1e-6)


class TestAeroKitEndToEndBenchParity(unittest.TestCase):
    def test_481_frame_sensor_bench_fixture_parity(self) -> None:
        self.assertTrue(SENSOR_BENCH_JSON.is_file(), f"Missing fixture {SENSOR_BENCH_JSON}")
        bench = json.loads(SENSOR_BENCH_JSON.read_text(encoding="utf-8"))
        ref_frames = bench["frames"]
        self.assertEqual(len(ref_frames), 481)

        tracker = aerokit.OCSORTCore()
        ekf = aerokit.TargetInEKFCore()
        ctrl = aerokit.GuidanceController3DCore()
        parser = aerokit.VisionUartParser()

        selected_id = -1
        dt = np.float32(0.05)
        conf_floor = np.float32(0.35)
        occlusion_frames = 46

        def f32(val: float) -> np.float32:
            return np.float32(val)

        def r_sin(angle: np.float32) -> np.float32:
            return np.float32(math.sin(float(angle)))

        def r_cos(angle: np.float32) -> np.float32:
            return np.float32(math.cos(float(angle)))

        for idx, ref in enumerate(ref_frames):
            t = np.float32(f32(idx) * dt)
            tx = f32(f32(3.8) * r_sin(f32(t * f32(0.28))) - f32(0.6))
            ty = f32(f32(-1.2) - f32(0.7) * r_sin(f32(t * f32(0.37))))
            tz = f32(f32(19.0) + f32(4.2) * r_cos(f32(t * f32(0.26))))
            tnorm = np.float32(math.sqrt(float(f32(tx * tx + ty * ty + tz * tz))))

            score = f32(f32(0.79) + f32(0.15) * r_sin(f32(t * f32(0.82) + f32(0.2))))
            occluded = (162 <= idx < 175) or (326 <= idx < 326 + occlusion_frames)
            visible = (not occluded) and (float(score) >= float(conf_floor))

            width = f32(f32(270.0) / tnorm)
            wire = aerokit.DetectionWire(
                float(f32(f32(320.0) + f32(600.0) * tx / tz + f32(0.5) * r_sin(f32(t * f32(7.5))))),
                float(f32(f32(240.0) + f32(600.0) * ty / tz + f32(0.4) * r_cos(f32(t * f32(6.3))))),
                float(f32(width + f32(0.55) * r_sin(f32(t * f32(4.0))))),
                float(f32(width * f32(0.73))),
                float(score),
                0,
            )
            pkt = aerokit.encode_detection_packet(idx, idx * 50, [wire] if visible else [])
            parsed_list = parser.feed_bytes(pkt)
            self.assertEqual(len(parsed_list), 1)
            frame = parsed_list[0]

            tracks = tracker.update(frame.detections)
            self.assertEqual(frame.count, ref["det"])
            self.assertEqual(len(tracks), ref["tracks"])

            selected = None
            for trk in tracks:
                if trk.track_id == selected_id:
                    selected = trk
                    break
                if selected is None or trk.score > selected.score:
                    selected = trk
            selected_id = selected.track_id if selected is not None else -1
            self.assertEqual(selected_id, ref["lock"])

            if selected is not None:
                est_pos, est_vel = ekf.update(
                    [selected.cx, selected.cy],
                    selected.w,
                    [0.0, 0.0, 0.0],
                    np.eye(3, dtype=np.float32),
                    float(dt),
                    float(f32(0.035)),
                )
                pr = ctrl.compute_pursuit_accel(
                    [0.0, 0.0, 0.0],
                    [10.0, 0.0, 0.0],
                    est_pos,
                    est_vel,
                    None,
                    aerokit.GuidanceMode.VectorPNG,
                )
                np.testing.assert_allclose(est_pos, ref["estimate"], atol=1.5e-4, rtol=1e-4)
                np.testing.assert_allclose(pr.a_cmd, ref["a"], atol=1.5e-4, rtol=1e-4)
            else:
                self.assertIsNone(ref["estimate"])
                self.assertIsNone(ref["a"])

        self.assertEqual(parser.crc_errors(), 0)
        self.assertEqual(parser.length_errors(), 0)


class TestAeroKitSimulatorBackendIntegration(unittest.TestCase):
    def test_6dof_simulator_cpp_matches_python_and_rejects_bad_backend(self) -> None:
        from guidance_pipeline import AutonomousGuidancePipeline
        from run_6dof_visual_sim import run_6dof_scenario

        with self.assertRaises(ValueError):
            AutonomousGuidancePipeline(backend="invalid")

        for scenario in ("pursuit_occlusion", "obstacle_avoidance"):
            py_res = run_6dof_scenario(scenario=scenario, save_video=False, backend="python", seed=42)
            cpp_res = run_6dof_scenario(scenario=scenario, save_video=False, backend="cpp", seed=42)

            self.assertEqual(cpp_res.backend, "cpp")
            self.assertTrue(cpp_res.reacquired_after_occlusion)
            self.assertEqual(cpp_res.occluded_frames, py_res.occluded_frames)
            self.assertLess(cpp_res.min_target_dist, 1.6)
            self.assertAlmostEqual(cpp_res.min_obstacle_dist, py_res.min_obstacle_dist, delta=0.1)


if __name__ == "__main__":
    unittest.main()
