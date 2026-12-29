#!/usr/bin/env python3
"""Feed official FAST-LIO XYZ pose to ArduPilot.

The Raspberry Pi runs official FAST-LIO and sends that pose to the flight
controller as ExternalNav. Arming, takeoff, hover, and every other flight
command stay in the web UI. The flight mount is fixed at pitch -20 deg and
roll 0 deg.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import socket
import subprocess
import sys
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

os.environ["MAVLINK20"] = "1"

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from drone.mount import (
    DEFAULT_MOUNT_PITCH_DEG,
    DEFAULT_MOUNT_ROLL_DEG,
    DEFAULT_MOUNT_YAW_DEG,
)

DEFAULT_ORIGIN = {"lat": 32.0853, "lon": 34.7818, "alt": 50.0}
DEFAULT_BRIDGE_URL = "http://127.0.0.1:8091/api/lio"
DEFAULT_RESTART_PORT = 8092
OFFICIAL_LIO_CONTAINER = "official-fastlio"
OFFICIAL_LIO_RESTART = ["sudo", "-n", "/usr/bin/docker", "restart", OFFICIAL_LIO_CONTAINER]
OFFICIAL_LIO_READY_SECONDS = 25.0
MAV_FRAME_LOCAL_FRD = 20
MAV_FRAME_BODY_FRD = 12
MAV_ESTIMATOR_TYPE_VIO = 3
NAN = float("nan")
POSE_HZ = 20.0
MAX_STEP_M = 1.5
MAX_SPEED_M_S = 8.0
MAX_RANGE_M = 100.0
MAX_SAMPLE_AGE_S = 0.40


def euler_to_quat(roll: float, pitch: float, yaw: float) -> list[float]:
    # Same body-FRD to local-NED quaternion ArduPilot SITL puts in ODOMETRY.
    cr2 = math.cos(roll * 0.5)
    cp2 = math.cos(pitch * 0.5)
    cy2 = math.cos(yaw * 0.5)
    sr2 = math.sin(roll * 0.5)
    sp2 = math.sin(pitch * 0.5)
    sy2 = math.sin(yaw * 0.5)
    return [
        cr2 * cp2 * cy2 + sr2 * sp2 * sy2,
        sr2 * cp2 * cy2 - cr2 * sp2 * sy2,
        cr2 * sp2 * cy2 + sr2 * cp2 * sy2,
        cr2 * cp2 * sy2 - sr2 * sp2 * cy2,
    ]


def quat_rotate_inverse(q: list[float], vx: float, vy: float, vz: float) -> tuple[float, float, float]:
    # Inverse rotation of q: local NED velocity into body FRD.
    w, x, y, z = q
    return quat_rotate([-w, x, y, z], vx, vy, vz)


def quat_rotate(q: list[float], vx: float, vy: float, vz: float) -> tuple[float, float, float]:
    w, x, y, z = q
    uvx = y * vz - z * vy
    uvy = z * vx - x * vz
    uvz = x * vy - y * vx
    uvx += uvx
    uvy += uvy
    uvz += uvz
    return (
        vx + w * uvx + y * uvz - z * uvy,
        vy + w * uvy + z * uvx - x * uvz,
        vz + w * uvz + x * uvy - y * uvx,
    )


def lio_to_ned(pose: dict) -> dict:
    # FAST-LIO2 starts with x forward, y left, z up.
    # ArduPilot NED/FRD is x forward, y right, z down.
    return {
        "north": float(pose["x"]),
        "east": float(-pose["y"]),
        "down": float(-pose["z"]),
        "vn": float(pose["vx"]),
        "ve": float(-pose["vy"]),
        "vd": float(-pose["vz"]),
        "roll": float(pose.get("roll", 0.0)),
        "pitch": float(pose.get("pitch", 0.0)),
        "yaw": float(-pose["yaw"]),
        "stamp": float(pose.get("stamp", 0.0)),
        "seq": int(pose.get("seq", 0)),
    }


def ned_velocity_to_body_frd(ned: dict) -> tuple[float, float, float]:
    # ArduPilot accepts ODOMETRY velocity only in BODY_FRD and rotates it
    # into the local frame with the attitude quaternion. Send body speed:
    # x forward, y right, z down.
    q = euler_to_quat(float(ned["roll"]), float(ned["pitch"]), float(ned["yaw"]))
    return quat_rotate_inverse(q, float(ned["vn"]), float(ned["ve"]), float(ned["vd"]))


class RelayClient:
    def __init__(self, host: str, port: int):
        self.sock = socket.create_connection((host, port), timeout=5)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock.settimeout(0.2)
        self.buf = b""
        hello = self.read_json(timeout=5)
        if hello.get("type") != "hello":
            raise RuntimeError("relay did not send hello")
        self.target_system = int(hello.get("target_system") or 1)
        self.target_component = int(hello.get("target_component") or 1)

    def close(self) -> None:
        try:
            self.sock.close()
        except OSError:
            pass

    def read_json(self, timeout: float) -> dict:
        deadline = time.time() + timeout
        while True:
            if b"\n" in self.buf:
                raw, self.buf = self.buf.split(b"\n", 1)
                if raw.strip():
                    return json.loads(raw.decode("utf-8"))
                continue
            remaining = deadline - time.time()
            if remaining <= 0:
                raise TimeoutError("timed out waiting for relay")
            self.sock.settimeout(remaining)
            chunk = self.sock.recv(4096)
            if not chunk:
                raise RuntimeError("relay closed the connection")
            self.buf += chunk

    def poll(self) -> list[dict]:
        messages = []
        self.sock.settimeout(0.0)
        try:
            while True:
                try:
                    chunk = self.sock.recv(8192)
                except BlockingIOError:
                    break
                except socket.timeout:
                    break
                if not chunk:
                    raise RuntimeError("relay closed the connection")
                self.buf += chunk
                while b"\n" in self.buf:
                    raw, self.buf = self.buf.split(b"\n", 1)
                    if raw.strip():
                        messages.append(json.loads(raw.decode("utf-8")))
        finally:
            self.sock.settimeout(0.2)
        return messages

    def send(self, msg: str, fields: dict) -> None:
        payload = {"type": "send", "msg": msg, "fields": fields}
        self.sock.sendall((json.dumps(payload) + "\n").encode("utf-8"))


def covariance_unknown(size: int) -> list[float]:
    values = [0.0] * size
    values[0] = NAN
    return values


def send_origin(relay: RelayClient) -> None:
    relay.send(
        "SET_GPS_GLOBAL_ORIGIN",
        {
            "target_system": relay.target_system,
            "latitude": int(round(DEFAULT_ORIGIN["lat"] * 1e7)),
            "longitude": int(round(DEFAULT_ORIGIN["lon"] * 1e7)),
            "altitude": int(round(DEFAULT_ORIGIN["alt"] * 1000)),
            "time_usec": 0,
        },
    )


def send_odometry(relay: RelayClient, ned: dict) -> None:
    q = euler_to_quat(float(ned["roll"]), float(ned["pitch"]), float(ned["yaw"]))
    body_vx, body_vy, body_vz = ned_velocity_to_body_frd(ned)
    relay.send(
        "ODOMETRY",
        {
            "time_usec": int(round(float(ned["stamp"]) * 1e6)),
            "frame_id": MAV_FRAME_LOCAL_FRD,
            "child_frame_id": MAV_FRAME_BODY_FRD,
            "x": ned["north"],
            "y": ned["east"],
            "z": ned["down"],
            "q": q,
            "vx": body_vx,
            "vy": body_vy,
            "vz": body_vz,
            "rollspeed": 0.0,
            "pitchspeed": 0.0,
            "yawspeed": 0.0,
            "pose_covariance": covariance_unknown(21),
            "velocity_covariance": covariance_unknown(21),
            "reset_counter": 0,
            "estimator_type": MAV_ESTIMATOR_TYPE_VIO,
            "quality": 80,
        },
    )


def pose_healthy(ned: dict, previous: dict | None) -> str | None:
    horiz = math.hypot(ned["north"], ned["east"])
    speed = math.hypot(ned["vn"], ned["ve"])
    if horiz > MAX_RANGE_M:
        return f"pose {horiz:.1f} m from origin"
    if speed > MAX_SPEED_M_S:
        return f"speed {speed:.1f} m/s"
    if previous is not None:
        step = math.dist(
            (ned["north"], ned["east"], ned["down"]),
            (previous["north"], previous["east"], previous["down"]),
        )
        if step > MAX_STEP_M:
            return f"pose jumped {step:.2f} m"
    return None


class OfficialLio:
    def __init__(self, url: str) -> None:
        self.url = url

    def pose(self) -> dict:
        try:
            with urllib.request.urlopen(self.url, timeout=0.3) as response:
                payload = json.loads(response.read().decode("utf-8"))
        except Exception:
            return {
                "valid": False,
                "stamp": 0.0,
                "seq": 0,
                "x": 0.0,
                "y": 0.0,
                "z": 0.0,
                "vx": 0.0,
                "vy": 0.0,
                "vz": 0.0,
                "vx_diff": 0.0,
                "vy_diff": 0.0,
                "vz_diff": 0.0,
                "diff_valid": False,
                "vel_source": "",
                "roll": 0.0,
                "pitch": 0.0,
                "yaw": 0.0,
            }
        pose = payload.get("pose") or {}
        return {
            "valid": bool(pose.get("valid")),
            "stamp": float(pose.get("stamp", 0.0)),
            "seq": int(pose.get("seq", 0)),
            "x": float(pose.get("x", 0.0)),
            "y": float(pose.get("y", 0.0)),
            "z": float(pose.get("z", 0.0)),
            "vx": float(pose.get("vx", 0.0)),
            "vy": float(pose.get("vy", 0.0)),
            "vz": float(pose.get("vz", 0.0)),
            "vx_diff": float(pose.get("vx_diff", 0.0)),
            "vy_diff": float(pose.get("vy_diff", 0.0)),
            "vz_diff": float(pose.get("vz_diff", 0.0)),
            "diff_valid": bool(pose.get("diff_valid")),
            "vel_source": str(pose.get("vel_source") or ""),
            "roll": float(pose.get("roll", 0.0)),
            "pitch": float(pose.get("pitch", 0.0)),
            "yaw": float(pose.get("yaw", 0.0)),
        }

    def close(self) -> None:
        return


class LioRestart:
    def __init__(self, bridge_url: str) -> None:
        self.bridge_url = bridge_url
        self.lock = threading.Lock()
        self.restarting = False
        self.error: str | None = None

    def snapshot(self) -> dict:
        with self.lock:
            return {"restarting": self.restarting, "error": self.error}

    def begin(self) -> dict:
        with self.lock:
            if self.restarting:
                return {"ok": False, "error": "FAST-LIO is already restarting."}
            self.restarting = True
            self.error = None
            return {"ok": True}

    def finish(self, error: str | None) -> None:
        with self.lock:
            self.restarting = False
            self.error = error


def restart_official_lio(control: LioRestart) -> None:
    error = None
    try:
        completed = subprocess.run(
            OFFICIAL_LIO_RESTART,
            check=False,
            capture_output=True,
            text=True,
            timeout=40,
        )
        if completed.returncode != 0:
            detail = (completed.stderr or completed.stdout or "docker restart failed").strip()
            raise RuntimeError(detail)
        deadline = time.time() + OFFICIAL_LIO_READY_SECONDS
        ready = False
        while time.time() < deadline:
            try:
                with urllib.request.urlopen(control.bridge_url, timeout=0.5) as response:
                    payload = json.loads(response.read().decode("utf-8"))
                pose = payload.get("pose") or {}
                if pose.get("valid"):
                    ready = True
                    break
            except Exception:
                pass
            time.sleep(0.2)
        if not ready:
            error = "FAST-LIO restarted, but the pose did not become valid. Hold the drone still and restart again."
    except Exception as exc:
        error = f"FAST-LIO restart failed: {exc}"
    control.finish(error)
    if error:
        print(f"[pose] {error}", flush=True)
    else:
        print("[pose] official FAST-LIO restarted", flush=True)


def start_restart_server(control: LioRestart, port: int) -> ThreadingHTTPServer:
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt: str, *args) -> None:
            return

        def _send(self, code: int, payload: dict) -> None:
            body = json.dumps(payload).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:
            if self.path != "/api/lio/restart":
                self._send(404, {"ok": False, "error": "not found"})
                return
            self._send(200, {"ok": True, **control.snapshot()})

        def do_POST(self) -> None:
            if self.path != "/api/lio/restart":
                self._send(404, {"ok": False, "error": "not found"})
                return
            started = control.begin()
            if not started.get("ok"):
                self._send(409, started)
                return
            threading.Thread(target=restart_official_lio, args=(control,), daemon=True).start()
            self._send(200, {"ok": True, "restarting": True})

    server = ThreadingHTTPServer(("0.0.0.0", port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"[pose] FAST-LIO restart http://0.0.0.0:{port}/api/lio/restart", flush=True)
    return server


def main() -> None:
    parser = argparse.ArgumentParser(description="Feed Livox XYZ pose to ArduPilot")
    parser.add_argument("--relay-host", default="127.0.0.1")
    parser.add_argument("--relay-port", type=int, default=8765)
    parser.add_argument("--bridge-url", default=DEFAULT_BRIDGE_URL)
    parser.add_argument("--restart-port", type=int, default=DEFAULT_RESTART_PORT)
    parser.add_argument("--fake", action="store_true", help="Send a stationary pose without a lidar")
    args = parser.parse_args()

    lio = None
    if not args.fake:
        print(
            f"[pose] official FAST-LIO {args.bridge_url}, "
            f"fixed mount roll={DEFAULT_MOUNT_ROLL_DEG:.1f} "
            f"pitch={DEFAULT_MOUNT_PITCH_DEG:.1f} yaw={DEFAULT_MOUNT_YAW_DEG:.1f} deg",
            flush=True,
        )
        lio = OfficialLio(args.bridge_url)
        print("[pose] waiting for official FAST-LIO pose", flush=True)

    restart_control = LioRestart(args.bridge_url)
    restart_server = start_restart_server(restart_control, args.restart_port)

    relay = RelayClient(args.relay_host, args.relay_port)
    print(f"[pose] relay ready, vehicle {relay.target_system}:{relay.target_component}", flush=True)
    send_origin(relay)
    print("[pose] requested EKF origin", flush=True)

    previous = None
    last_stamp = None
    last_print = 0.0
    last_origin = time.time()
    period = 1.0 / POSE_HZ
    try:
        while True:
            started = time.time()
            for payload in relay.poll():
                if payload.get("type") == "relay_error":
                    print(f"[pose] relay error: {payload.get('error')}", flush=True)
                elif payload.get("type") == "mavlink" and payload.get("msg") == "STATUSTEXT":
                    text = (payload.get("fields") or {}).get("text")
                    if text:
                        print(f"[pose] FC: {text}", flush=True)

            if args.fake:
                ned = {
                    "north": 0.0, "east": 0.0, "down": 0.0,
                    "vn": 0.0, "ve": 0.0, "vd": 0.0,
                    "roll": 0.0, "pitch": 0.0, "yaw": 0.0,
                    "stamp": time.time(), "seq": 0,
                }
                valid = True
            else:
                pose = lio.pose()
                valid = bool(pose["valid"])
                ned = lio_to_ned(pose) if valid else None

            if valid and ned is not None:
                stamp = float(ned["stamp"])
                age = time.time() - stamp
                if stamp <= 0.0 or age > MAX_SAMPLE_AGE_S or age < -0.20:
                    valid = False
                elif last_stamp is not None and stamp <= last_stamp:
                    # Duplicate or out-of-order sample. Do not resend it.
                    ned = None
                else:
                    reason = pose_healthy(ned, previous)
                    if reason is None:
                        send_odometry(relay, ned)
                        previous = ned
                        last_stamp = stamp
                    else:
                        print(f"[pose] holding pose feed: {reason}", flush=True)
                        previous = None
                        last_stamp = stamp
            elif time.time() - last_print >= 1.0:
                print("[pose] waiting for a valid official FAST-LIO pose", flush=True)

            if time.time() - last_origin > 5.0:
                send_origin(relay)
                last_origin = time.time()

            now = time.time()
            if valid and ned is not None and now - last_print >= 1.0:
                body_vx, body_vy, body_vz = ned_velocity_to_body_frd(ned)
                print(
                    f"[pose] ned n={ned['north']:.2f} e={ned['east']:.2f} d={ned['down']:.2f} "
                    f"vn={ned['vn']:.2f} ve={ned['ve']:.2f} "
                    f"yaw={math.degrees(ned['yaw']):.1f} "
                    f"body vx={body_vx:.2f} vy={body_vy:.2f} vz={body_vz:.2f}",
                    flush=True,
                )
                last_print = now
            elif not valid:
                last_print = now

            sleep_for = period - (time.time() - started)
            if sleep_for > 0:
                time.sleep(sleep_for)
    except KeyboardInterrupt:
        print("[pose] stopping", flush=True)
    finally:
        relay.close()
        restart_server.shutdown()
        if lio is not None:
            lio.close()


if __name__ == "__main__":
    main()
