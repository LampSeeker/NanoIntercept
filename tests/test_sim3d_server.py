import json
import sys
import threading
import unittest
import urllib.error
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from sim3d_server import THREE_DIR, create_server, simulate_episode


class TestSim3DServer(unittest.TestCase):
    def test_simulate_all_scenarios(self):
        res_m, jpegs_m = simulate_episode({"scenario": "maneuvering_3d", "max_steps": 220}, render_cam=False)
        self.assertLess(res_m["summary"]["min_target_dist"], 1.8)
        self.assertEqual(len(jpegs_m), 0)

        res_occ, jpegs_occ = simulate_episode({"scenario": "pursuit_occlusion", "max_steps": 200}, render_cam=True)
        self.assertGreater(res_occ["summary"]["occluded_frames"], 5)
        self.assertTrue(res_occ["summary"]["reacquired_after_occlusion"])
        self.assertLess(res_occ["summary"]["min_target_dist"], 1.8)
        self.assertEqual(len(jpegs_occ), len(res_occ["frames"]))

        res_avd, _ = simulate_episode({"scenario": "obstacle_avoidance", "max_steps": 220}, render_cam=False)
        self.assertGreater(res_avd["summary"]["min_obstacle_dist"], 0.05)
        self.assertLess(res_avd["summary"]["min_target_dist"], 1.8)

    def test_http_server_endpoints(self):
        server = create_server(host="127.0.0.1", port=0)
        port = server.server_address[1]
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        base = f"http://127.0.0.1:{port}"

        try:
            with urllib.request.urlopen(f"{base}/", timeout=5) as resp:
                self.assertEqual(resp.status, 200)
                html = resp.read().decode("utf-8")
                self.assertIn("3D 자율 유도·추적 시뮬레이터", html)

            with urllib.request.urlopen(f"{base}/api/health", timeout=5) as resp:
                health = json.loads(resp.read().decode("utf-8"))
                self.assertEqual(health["status"], "ok")

            if THREE_DIR.exists():
                with urllib.request.urlopen(f"{base}/vendor/three/build/three.module.js", timeout=5) as resp:
                    self.assertEqual(resp.status, 200)
                    self.assertGreater(len(resp.read()), 1000)

            req = urllib.request.Request(
                f"{base}/api/simulate",
                data=json.dumps({"scenario": "maneuvering_3d", "max_steps": 60, "render_cam": True}).encode("utf-8"),
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib.request.urlopen(req, timeout=15) as resp:
                self.assertEqual(resp.status, 200)
                payload = json.loads(resp.read().decode("utf-8"))
                self.assertEqual(len(payload["frames"]), 60)
                self.assertTrue(payload["summary"]["has_cam_frames"])

            with urllib.request.urlopen(f"{base}/api/cam_frame?step=0", timeout=5) as resp:
                self.assertEqual(resp.status, 200)
                self.assertEqual(resp.headers.get("Content-Type"), "image/jpeg")
                jpeg_bytes = resp.read()
                self.assertTrue(jpeg_bytes.startswith(b"\xff\xd8"))

            with self.assertRaises(urllib.error.HTTPError) as ctx:
                urllib.request.urlopen(f"{base}/vendor/three/../../sim3d_server.py", timeout=5)
            self.assertEqual(ctx.exception.code, 404)
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=3)


if __name__ == "__main__":
    unittest.main()
