"""Connect the browser's 3D card scene to the ESP32-S3 QEMU serial console."""
import argparse
import json
import queue
import subprocess
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
IMAGE = Path(__file__).resolve().parent / "build" / "selftest-flash.bin"


def read_replies(pipe, replies):
    for line in pipe:
        if line.startswith(b"LAB "):
            replies.put(line[4:].strip().decode("ascii"))


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path != "/":
            self.send_error(404)
            return
        self.reply((ROOT / "web/board-lab/qemu.html").read_bytes(), "text/html; charset=utf-8")

    def do_POST(self):
        if self.path != "/card":
            self.send_error(404)
            return
        length = self.headers.get("Content-Length", "")
        if not length.isdecimal() or len(length) > 2 or int(length) > 32:
            self.send_error(400)
            return
        color = self.rfile.read(int(length))
        labels = {b"blue": b"SEA", b"yellow": b"DECK", b"empty": b"NONE"}
        if color not in labels:
            self.send_error(400)
            return
        try:
            state = self.server.exchange(labels[color] + b"\n")
        except (OSError, queue.Empty):
            self.send_error(503, "ESP32-S3 serial link is unavailable")
            return
        self.reply(json.dumps({"state": state}).encode(), "application/json")

    def reply(self, body, content_type):
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--test", action="store_true")
    args = parser.parse_args()
    cmd = ["qemu-system-xtensa", "-M", "esp32s3", "-m", "32M", "-nographic",
           "-serial", "mon:stdio", "-drive",
           f"file={IMAGE.name},if=mtd,format=raw,snapshot=on"]
    replies = queue.Queue()
    with subprocess.Popen(cmd, cwd=IMAGE.parent, stdin=subprocess.PIPE,
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT) as vm:
        try:
            threading.Thread(target=read_replies, args=(vm.stdout, replies), daemon=True).start()
            if replies.get(timeout=15) != "READY":
                raise RuntimeError("Unexpected boot reply")
            link_ready = True

            def exchange(data):
                nonlocal link_ready
                if not link_ready:
                    raise OSError("Serial link needs a restart")
                vm.stdin.write(data)
                vm.stdin.flush()
                try:
                    return replies.get(timeout=2)
                except queue.Empty:
                    # A delayed reply could otherwise be mistaken for the next reply.
                    link_ready = False
                    raise

            if args.test:
                vm.stdin.write(b"DE")
                vm.stdin.flush()
                for data, expected in ((b"CK\n", "DECK"), (b"?\n", "ERROR"),
                                       (b"A" * 18 + b"\n", "ERROR"),
                                       (b"SEA\n", "SEA"), (b"NONE\n", "NONE")):
                    result = exchange(data)
                    if result != expected:
                        raise RuntimeError(f"Expected {expected}, got {result}")
                print("QEMU UART card test passed")
                return

            with HTTPServer(("127.0.0.1", 8765), Handler) as server:
                server.exchange = exchange
                print("Board Lab: http://127.0.0.1:8765", flush=True)
                server.serve_forever()
        finally:
            vm.terminate()


if __name__ == "__main__":
    main()
