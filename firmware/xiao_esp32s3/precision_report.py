"""Compare fixed-window statistics from the host and ESP32-S3 logs."""
import math
import re
import sys
from pathlib import Path


def read_windows(log):
    windows = []
    for line in log.splitlines():
        if line.startswith("precision "):
            _, index, *raw = line.split()
            values = tuple(map(float, raw))
            if int(index) != len(windows) or len(values) != 6:
                raise ValueError(f"Malformed window: {line}")
            if not all(map(math.isfinite, values)):
                raise ValueError(f"Nonfinite result: {line}")
            windows.append(values)
    if len(windows) != 33:
        raise ValueError(f"Expected 33 windows, received {len(windows)}")
    return windows


def main(directory):
    host = read_windows((directory / "precision-host.log").read_text())
    qemu_log = (directory / "qemu.log").read_text(encoding="utf-8")
    qemu = read_windows(qemu_log)
    stack = re.search(r"precision_stack before_B=(\d+) after_B=(\d+)", qemu_log)
    if not stack or not 0 < int(stack[2]) <= int(stack[1]):
        raise ValueError("Missing or invalid stack measurement")
    report = [
        "| Environment | Input | Statistic | Max absolute error | Max relative error |",
        "| --- | --- | --- | ---: | ---: |",
    ]
    for platform, windows in (("WSL", host), ("QEMU", qemu)):
        for method, mean_column, variance_column in (
            ("Direct float", 0, 2),
            ("Centered float", 4, 5),
        ):
            for label, column, reference in (
                ("Mean", mean_column, 1),
                ("Population variance", variance_column, 3),
            ):
                errors = [abs(row[column] - row[reference]) for row in windows]
                relative = [error / abs(row[reference]) for error, row in zip(errors, windows)]
                report.append(f"| {platform} | {method} | {label} | {max(errors):.9g} | {max(relative):.9g} |")
    differences = [max(abs(x[column] - y[column]) for x, y in zip(host, qemu))
                   for column in range(6)]
    report += [
        "",
        f"Maximum WSL–QEMU difference by output column: {differences}",
        f"Main task minimum stack margin before/after experiment: {stack[1]} / {stack[2]} B",
    ]
    output = "\n".join(report) + "\n"
    (directory / "precision.md").write_text(output, encoding="utf-8")
    print(output, end="")


if __name__ == "__main__":
    main(Path(sys.argv[1]))
