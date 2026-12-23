import argparse
import io
import subprocess
from pathlib import Path
from statistics import median
from time import perf_counter_ns

import numpy as np


SAMPLE_COUNT = 32_768
REPETITIONS = 9


def make_samples():
    rng = np.random.default_rng(42)
    samples = np.column_stack((
        rng.integers(-40, 41, size=(SAMPLE_COUNT, 3)),
        rng.integers(-10, 11, size=(SAMPLE_COUNT, 3)),
        rng.integers(1, 11, size=SAMPLE_COUNT),
        rng.integers(0, 21, size=SAMPLE_COUNT),
    )).astype(np.float64)
    samples[:6] = [
        (10, 1, 0, -2, 0, 0, 2, 10),
        (10, 2, 0, -2, 0, 0, 2, 10),
        (10, 3, 0, -2, 0, 0, 2, 10),
        (10, 0, 0, -2, 0, 0, 2, 3),
        (1, 0, 0, 2, 0, 0, 2, 10),
        (0, 0, 1, 0, 0, 0, 2, 10),
    ]
    return samples


def numpy_per_case(samples, results):
    for i, (position, velocity, radius, horizon) in enumerate(samples):
        speed_sq = np.dot(velocity, velocity)
        time_s = 0.0
        if speed_sq > 0.0:
            time_s = max(0.0, min(-np.dot(position, velocity) / speed_sq, horizon))
        distance_m = np.linalg.norm(position + time_s * velocity)
        results[i] = time_s, distance_m, distance_m <= radius
    return results


def numpy_batch(position, velocity, radius, horizon):
    speed_sq = np.einsum("ij,ij->i", velocity, velocity)
    projection = np.einsum("ij,ij->i", position, velocity)
    times = np.zeros_like(speed_sq)
    np.divide(-projection, speed_sq, out=times, where=speed_sq > 0.0)
    np.clip(times, 0.0, horizon, out=times)
    distances = np.linalg.norm(position + times[:, None] * velocity, axis=1)
    return np.column_stack((times, distances, distances <= radius))


def time_numpy(compute, *args):
    results = compute(*args)
    timings = []
    for _ in range(REPETITIONS):
        start = perf_counter_ns()
        results = compute(*args)
        timings.append((perf_counter_ns() - start) / SAMPLE_COUNT)
    return timings, results


def time_cpp(executable, samples):
    stream = io.StringIO()
    stream.write(f"{SAMPLE_COUNT} {REPETITIONS}\n")
    np.savetxt(stream, samples, fmt="%.0f")
    process = subprocess.run(
        [str(executable.resolve())],
        input=stream.getvalue(), text=True, stdout=subprocess.PIPE, check=True,
    )
    output = io.StringIO(process.stdout)
    runs = np.loadtxt(output, max_rows=REPETITIONS)
    results = np.loadtxt(output)
    np.testing.assert_array_equal(runs[:, 1], np.count_nonzero(results[:, 2]))
    return runs[:, 0], results


def main():
    parser = argparse.ArgumentParser(description="Compare offline closest-approach calculations.")
    parser.add_argument("executable", type=Path, help="Path to benchmark_collision_risk")
    executable = parser.parse_args().executable
    if not executable.is_file():
        parser.error(f"executable not found: {executable}")

    samples = make_samples()
    position, velocity = samples[:, :3], samples[:, 3:6]
    radius, horizon = samples[:, 6], samples[:, 7]
    cases = list(zip(position, velocity, radius, horizon))

    cpp_times, cpp_results = time_cpp(executable, samples)
    scalar_times, scalar_results = time_numpy(
        numpy_per_case, cases, np.empty((SAMPLE_COUNT, 3)))
    batch_times, batch_results = time_numpy(numpy_batch, position, velocity, radius, horizon)

    expected = np.array([(5, 1, 1), (5, 2, 1), (5, 3, 0), (3, 4, 0), (0, 1, 1), (0, 1, 1)])
    np.testing.assert_allclose(cpp_results[:len(expected)], expected, atol=1e-12, rtol=1e-12)
    for results in (scalar_results, batch_results):
        np.testing.assert_allclose(cpp_results[:, :2], results[:, :2], atol=1e-12, rtol=1e-12)
        np.testing.assert_array_equal(cpp_results[:, 2], results[:, 2])

    print(f"{SAMPLE_COUNT:,} cases, {REPETITIONS} timed runs, all results matched")
    for label, timings in (
        ("C++", cpp_times), ("NumPy per case", scalar_times), ("NumPy batch", batch_times),
    ):
        print(f"{label:16} {median(timings) / 1000:8.3f} us/case"
              f"  (range {min(timings) / 1000:.3f}-{max(timings) / 1000:.3f})")
    for label, timings in (("NumPy per case", scalar_times), ("NumPy batch", batch_times)):
        speedup = median(timings) / median(cpp_times)
        print(f"{label:16} / C++ time: {speedup:.2f}x")


if __name__ == "__main__":
    main()
