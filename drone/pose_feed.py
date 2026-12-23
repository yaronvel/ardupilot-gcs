#!/usr/bin/env python3
"""Feed Livox XYZ pose to ArduPilot.

The Raspberry Pi owns the Mid-360S and FAST-LIO2 estimate. It sends that
pose to the flight controller as ExternalNav. Arming, takeoff, hover, and
every other flight command stay in the web UI.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import socket
import sys
import time
from pathlib import Path

os.environ["MAVLINK20"] = "1"

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from livox.protocol import DEV_TYPE_MID360S

DEFAULT_ORIGIN = {"lat": 32.0853, "lon": 34.7818, "alt": 50.0}
MAV_FRAME_LOCAL_FRD = 20
MAV_FRAME_BODY_FRD = 12
MAV_ESTIMATOR_TYPE_VIO = 3
NAN = float("nan")
POSE_HZ = 20.0
MAX_STEP_M = 1.5
MAX_SPEED_M_S = 8.0
MAX_RANGE_M = 100.0


def yaw_to_quat(yaw: float) -> list[float]:
    half = 0.5 * yaw
    return [math.cos(half), 0.0, 0.0, math.sin(half)]


def lio_to_ned(pose: dict) -> dict:
    # FAST-LIO2 starts with x forward, y left, z up.
    return {
        "north": float(pose["x"]),
        "east": float(-pose["y"]),
        "down": float(-pose["z"]),
        "vn": float(pose["vx"]),
        "ve": float(-pose["vy"]),
        "vd": float(-pose["vz"]),
        "yaw": float(-pose["yaw"]),
    }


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
    relay.send(
        "ODOMETRY",
        {
            "time_usec": int(time.time() * 1e6),
            "frame_id": MAV_FRAME_LOCAL_FRD,
            "child_frame_id": MAV_FRAME_BODY_FRD,
            "x": ned["north"],
            "y": ned["east"],
            "z": ned["down"],
            "q": yaw_to_quat(ned["yaw"]),
            "vx": ned["vn"],
            "vy": ned["ve"],
            "vz": ned["vd"],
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


def start_lidar(lidar_ip: str, host_ip: str):
    from drone.fastlio import FastLIO2Runner
    from drone.livox import Mid360SClient

    lidar = Mid360SClient(lidar_ip=lidar_ip, host_ip=host_ip)
    info = lidar.discover()
    if info is None:
        print("[pose] Mid-360S discovery timed out; still listening for packets", flush=True)
    else:
        print(
            f"[pose] lidar type={info['dev_type']} sn={info['serial']} ip={info['lidar_ip']}",
            flush=True,
        )
        if info["dev_type"] != DEV_TYPE_MID360S:
            print("[pose] warning: discovered device is not Mid-360S type 35", flush=True)
        if info.get("lidar_ip"):
            lidar.lidar_ip = info["lidar_ip"]
    lidar.configure()
    lio = FastLIO2Runner(lidar)
    return lidar, lio


def main() -> None:
    parser = argparse.ArgumentParser(description="Feed Livox XYZ pose to ArduPilot")
    parser.add_argument("--relay-host", default="127.0.0.1")
    parser.add_argument("--relay-port", type=int, default=8765)
    parser.add_argument("--lidar-ip", default="192.168.1.12")
    parser.add_argument("--host-ip", default="192.168.1.5")
    parser.add_argument("--fake", action="store_true", help="Send a stationary pose without a lidar")
    args = parser.parse_args()

    lidar = None
    lio = None
    if not args.fake:
        lidar, lio = start_lidar(args.lidar_ip, args.host_ip)
        print("[pose] FAST-LIO2 waiting for IMU init and first scans", flush=True)

    relay = RelayClient(args.relay_host, args.relay_port)
    print(f"[pose] relay ready, vehicle {relay.target_system}:{relay.target_component}", flush=True)
    send_origin(relay)
    print("[pose] requested EKF origin", flush=True)

    previous = None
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
                    "vn": 0.0, "ve": 0.0, "vd": 0.0, "yaw": 0.0,
                }
                valid = True
            else:
                pose = lio.pose()
                valid = bool(pose["valid"])
                ned = lio_to_ned(pose) if valid else None

            if valid and ned is not None:
                reason = pose_healthy(ned, previous)
                if reason is None:
                    send_odometry(relay, ned)
                    previous = ned
                else:
                    print(f"[pose] holding pose feed: {reason}", flush=True)
                    previous = None
            elif time.time() - last_print >= 1.0:
                print("[pose] waiting for a valid lidar pose", flush=True)

            if time.time() - last_origin > 5.0:
                send_origin(relay)
                last_origin = time.time()

            now = time.time()
            if valid and ned is not None and now - last_print >= 1.0:
                print(
                    f"[pose] ned n={ned['north']:.2f} e={ned['east']:.2f} d={ned['down']:.2f} "
                    f"vn={ned['vn']:.2f} ve={ned['ve']:.2f}",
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
        if lio is not None:
            lio.close()
        if lidar is not None:
            lidar.close()


if __name__ == "__main__":
    main()
