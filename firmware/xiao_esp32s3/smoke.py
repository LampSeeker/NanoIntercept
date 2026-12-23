"""Boot the merged image in Espressif QEMU, without attaching a serial device."""
import re
import subprocess
import sys
from pathlib import Path

cmd = ["qemu-system-xtensa", "-M", "esp32s3", "-m", "32M", "-nographic",
       "-serial", "mon:stdio",
       "-drive", "file=selftest-flash.bin,if=mtd,format=raw,snapshot=on"]
with subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT) as vm:
    try:
        output, _ = vm.communicate(timeout=12)
    except subprocess.TimeoutExpired:
        vm.terminate()
        output, _ = vm.communicate(timeout=5)
log = output.decode(errors="replace")
Path(sys.argv[1]).write_text(log, encoding="utf-8")
print(log[-1100:])
rows = re.findall(r"sample=(\d+) internal_free_B=(\d+) min_free_B=(\d+) largest_B=(\d+) stack_margin_B=(\d+)", log)
if ("sum=16" not in log or "XIAO self-test complete" not in log
        or [r[0] for r in rows] != list("12345")
        or any(int(x) <= 0 for r in rows for x in r[1:])
        or "Guru Meditation" in log or "abort() was called" in log):
    raise SystemExit("QEMU smoke test failed. See build/qemu.log")
print("ESP32-S3 QEMU smoke test passed")
