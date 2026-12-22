#!/usr/bin/env python3
"""Start the local simulator (optional), the thin relay, and the GCS web UI."""

from __future__ import annotations

import argparse
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

os.environ["MAVLINK20"] = "1"

ROOT = Path(__file__).resolve().parent
PY = sys.executable


def spawn(args: list[str]) -> subprocess.Popen:
    return subprocess.Popen(args, cwd=ROOT)


def main() -> None:
    parser = argparse.ArgumentParser(description="Run ArduPilot GCS")
    parser.add_argument("--no-sim", action="store_true", help="Do not start the built-in Copter simulator")
    parser.add_argument("--master", default="tcp:127.0.0.1:5760", help="MAVLink URL the relay should use")
    parser.add_argument("--http-port", type=int, default=8080)
    parser.add_argument("--relay-port", type=int, default=8765)
    args = parser.parse_args()

    children: list[subprocess.Popen] = []

    def shutdown(*_args) -> None:
        for child in children:
            if child.poll() is None:
                child.send_signal(signal.SIGTERM)
        deadline = time.time() + 3
        for child in children:
            remaining = max(0.1, deadline - time.time())
            try:
                child.wait(timeout=remaining)
            except subprocess.TimeoutExpired:
                child.kill()
        sys.exit(0)

    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)

    if not args.no_sim:
        children.append(spawn([PY, str(ROOT / "sim" / "copter.py"), "--url", "tcpin:0.0.0.0:5760"]))
        time.sleep(0.4)

    children.append(
        spawn(
            [
                PY,
                str(ROOT / "relay" / "relay.py"),
                "--master",
                args.master,
                "--port",
                str(args.relay_port),
            ]
        )
    )
    time.sleep(0.8)
    children.append(
        spawn(
            [
                PY,
                str(ROOT / "gcs" / "server.py"),
                "--port",
                str(args.http_port),
                "--relay-port",
                str(args.relay_port),
            ]
        )
    )

    print(f"GCS UI: http://127.0.0.1:{args.http_port}", flush=True)
    print("Ctrl+C to stop.", flush=True)

    while True:
        for child in children:
            code = child.poll()
            if code is not None:
                print(f"process exited with {code}: {child.args}", flush=True)
                shutdown()
        time.sleep(0.4)


if __name__ == "__main__":
    os.chdir(ROOT)
    main()
