import time
from pathlib import Path
import numpy as np

from .pipeline import AutonomousGuidancePipeline


def run_benchmark(num_steps: int = 200, warmup: int = 20):
    pipe = AutonomousGuidancePipeline(use_gmc=False, use_kalman_net=False)
    dt = 0.02

    inputs = []
    for k in range(num_steps):
        t = k * dt
        self_pos = np.array([12.0 * t, 0.5 * np.sin(t), 15.0], dtype=np.float64)
        self_vel = np.array([12.0, 0.5 * np.cos(t), 0.0], dtype=np.float64)
        self_rot = np.eye(3, dtype=np.float64)

        if 100 <= k < 110:
            dets = np.empty((0, 6), dtype=np.float64)
        else:
            cx = 320.0 + 35.0 * np.sin(1.5 * t)
            cy = 240.0 - 20.0 * np.cos(1.2 * t)
            w = 32.0 + 18.0 * (k / num_steps)
            h = w * 0.65
            dets = np.array([[cx, cy, w, h, 0.94, 0.0]], dtype=np.float64)

        obs_pos = np.array([25.0, 0.2, 15.0], dtype=np.float64)
        obs_vel = np.array([-2.0, 0.0, 0.0], dtype=np.float64)
        inputs.append((self_pos, self_vel, self_rot, dets, [(obs_pos, obs_vel)]))

    for self_pos, self_vel, self_rot, dets, obs in inputs[:warmup]:
        pipe.step_from_detections(dets, self_pos, self_vel, self_rot, dt=dt, obstacle_states=obs)

    pipe.reset()
    outputs = []
    t0 = time.perf_counter()
    for self_pos, self_vel, self_rot, dets, obs in inputs:
        out = pipe.step_from_detections(dets, self_pos, self_vel, self_rot, dt=dt, obstacle_states=obs)
        outputs.append(out)
    elapsed_ms = (time.perf_counter() - t0) * 1000.0

    cpp_dir = Path("src/cpp")
    in_path = cpp_dir / "bench_input.txt"
    ref_path = cpp_dir / "bench_ref_py.txt"

    with open(in_path, "w") as f_in, open(ref_path, "w") as f_ref:
        f_in.write(f"{num_steps}\n")
        for (self_pos, self_vel, _, dets, obs), out in zip(inputs, outputs):
            obs_p, obs_v = obs[0]
            has_det = 1 if len(dets) > 0 else 0
            d = dets[0] if has_det else np.zeros(6)
            f_in.write(
                f"{self_pos[0]:.15g} {self_pos[1]:.15g} {self_pos[2]:.15g} "
                f"{self_vel[0]:.15g} {self_vel[1]:.15g} {self_vel[2]:.15g} "
                f"{obs_p[0]:.15g} {obs_p[1]:.15g} {obs_p[2]:.15g} "
                f"{obs_v[0]:.15g} {obs_v[1]:.15g} {obs_v[2]:.15g} "
                f"{has_det} {d[0]:.15g} {d[1]:.15g} {d[2]:.15g} {d[3]:.15g} {d[4]:.15g} {int(d[5])}\n"
            )
            tid = out.target_track_id if out.target_track_id is not None else -1
            f_ref.write(
                f"{tid} {int(out.target_occluded)} "
                f"{out.a_cmd[0]:.15g} {out.a_cmd[1]:.15g} {out.a_cmd[2]:.15g} "
                f"{out.thrust_des:.15g} "
                f"{out.omega_des[0]:.15g} {out.omega_des[1]:.15g} {out.omega_des[2]:.15g}\n"
            )

    us_per_step = (elapsed_ms * 1000.0) / num_steps
    print(f"[Python Benchmark] {num_steps} steps | Total: {elapsed_ms:.3f} ms | Avg: {us_per_step:.2f} us/step ({1e6/us_per_step:,.0f} Hz)")


if __name__ == "__main__":
    run_benchmark()
