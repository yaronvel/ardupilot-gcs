#!/usr/bin/env python3
"""Start the 3D office simulator, the view-only UI, and optionally the Pi skeleton."""

from __future__ import annotations

import argparse
import os
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path

os.environ["MAVLINK20"] = "1"

ROOT = Path(__file__).resolve().parent
PY = sys.executable
sys.path.insert(0, str(ROOT))

from livox.protocol import HOST_MONITOR_PORT, PointPacket, parse_data_packet


def spawn(args: list[str]) -> subprocess.Popen:
    return subprocess.Popen(args, cwd=ROOT)


def port_in_use(host: str, port: int, sock_type: int = socket.SOCK_STREAM) -> bool:
    sock = socket.socket(socket.AF_INET, sock_type)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        sock.bind((host, port))
    except OSError:
        return True
    finally:
        sock.close()
    return False


def require_free_ports(http_port: int, viewer_port: int, with_drone: bool) -> None:
    checks = [
        ("MAVLink", "0.0.0.0", 5760, socket.SOCK_STREAM),
        ("viewer telemetry", "127.0.0.1", viewer_port, socket.SOCK_STREAM),
        ("web UI", "127.0.0.1", http_port, socket.SOCK_STREAM),
        ("Mid-360S discovery", "0.0.0.0", 56000, socket.SOCK_DGRAM),
        ("Mid-360S command", "0.0.0.0", 56100, socket.SOCK_DGRAM),
        ("Mid-360S points", "0.0.0.0", 56300, socket.SOCK_DGRAM),
        ("Mid-360S IMU", "0.0.0.0", 56400, socket.SOCK_DGRAM),
        ("lidar console monitor", "127.0.0.1", HOST_MONITOR_PORT, socket.SOCK_DGRAM),
    ]
    if with_drone:
        checks.extend(
            [
                ("Pi command", "0.0.0.0", 56101, socket.SOCK_DGRAM),
                ("Pi points", "0.0.0.0", 56301, socket.SOCK_DGRAM),
                ("Pi IMU", "0.0.0.0", 56401, socket.SOCK_DGRAM),
            ]
        )
    busy = [f"{name} {host}:{port}" for name, host, port, sock_type in checks if port_in_use(host, port, sock_type)]
    if not busy:
        return
    print("Cannot start the office simulation because these ports are already in use:", flush=True)
    for item in busy:
        print(f"  {item}", flush=True)
    print("Stop the previous run_office.py process, then start again.", flush=True)
    print("If the old window is gone:  pkill -f 'office_sim/server.py|viewer/server.py|drone/flight.py|run_office.py'", flush=True)
    sys.exit(1)


def open_lidar_monitor() -> socket.socket:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("127.0.0.1", HOST_MONITOR_PORT))
    sock.setblocking(False)
    return sock


def read_lidar_points(sock: socket.socket) -> list[tuple[float, float, float, int, int]]:
    points: list[tuple[float, float, float, int, int]] = []
    while True:
        try:
            data, _addr = sock.recvfrom(2048)
        except BlockingIOError:
            break
        except OSError:
            break
        parsed = parse_data_packet(data)
        if isinstance(parsed, PointPacket):
            points.extend(parsed.points)
    return points


def print_lidar_points(points: list[tuple[float, float, float, int, int]]) -> None:
    print(f"[lidar] {len(points)} raw Mid-360S points", flush=True)
    for x, y, z, reflectivity, tag in points[:96]:
        print(
            f"  x={x:7.3f}  y={y:7.3f}  z={z:7.3f}  reflectivity={reflectivity:3d}  tag={tag}",
            flush=True,
        )


def wait_started(child: subprocess.Popen, label: str, settle: float = 0.8) -> None:
    deadline = time.time() + settle
    while time.time() < deadline:
        code = child.poll()
        if code is not None:
            print(f"{label} exited during startup with {code}", flush=True)
            sys.exit(code or 1)
        time.sleep(0.1)


def main() -> None:
    parser = argparse.ArgumentParser(description="Run the Pi-controlled office simulation")
    parser.add_argument("--http-port", type=int, default=8080)
    parser.add_argument("--viewer-port", type=int, default=8770)
    parser.add_argument("--point-rate", type=int, default=200000)
    parser.add_argument("--with-drone", action="store_true", help="Also start the Pi flight skeleton")
    parser.add_argument("--takeoff-alt", type=float, default=2.15)
    parser.add_argument("--gps-enable", type=int, default=0, help="0 disables GPS")
    parser.add_argument("--flow-noise", type=float, default=1.40, help="Optical flow noise, m/s")
    args = parser.parse_args()

    require_free_ports(args.http_port, args.viewer_port, args.with_drone)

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

    children.append(
        spawn(
            [
                PY,
                str(ROOT / "office_sim" / "server.py"),
                "--mavlink",
                "tcpin:0.0.0.0:5760",
                "--viewer-port",
                str(args.viewer_port),
                "--point-rate",
                str(args.point_rate),
                "--gps-enable",
                str(args.gps_enable),
                "--flow-noise",
                str(args.flow_noise),
            ]
        )
    )
    wait_started(children[-1], "office simulator")
    time.sleep(0.4)
    children.append(
        spawn(
            [
                PY,
                str(ROOT / "viewer" / "server.py"),
                "--port",
                str(args.http_port),
                "--sim-port",
                str(args.viewer_port),
            ]
        )
    )
    wait_started(children[-1], "office viewer")
    time.sleep(0.4)
    if args.with_drone:
        children.append(
            spawn(
                [
                    PY,
                    str(ROOT / "drone" / "flight.py"),
                    "--master",
                    "tcp:127.0.0.1:5760",
                    "--takeoff-alt",
                    str(args.takeoff_alt),
                ]
            )
        )
        wait_started(children[-1], "Pi flight skeleton")

    print(f"Office viewer: http://127.0.0.1:{args.http_port}", flush=True)
    print("Pi skeleton: python drone/flight.py", flush=True)
    print("Ctrl+C to stop.", flush=True)

    monitor = open_lidar_monitor()
    latest_points: list[tuple[float, float, float, int, int]] = []
    last_print = 0.0

    while True:
        for child in children:
            code = child.poll()
            if code is not None:
                print(f"process exited with {code}: {child.args}", flush=True)
                shutdown()
        fresh = read_lidar_points(monitor)
        if fresh:
            latest_points = fresh
        now = time.time()
        if latest_points and now - last_print >= 1.0:
            #print_lidar_points(latest_points)
            last_print = now
        time.sleep(0.05)


if __name__ == "__main__":
    os.chdir(ROOT)
    main()
