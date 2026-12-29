#!/usr/bin/env python3
"""Record a disarmed ExternalNav experiment.

Captures FAST-LIO pose, LOCAL_POSITION_NED with both time_boot_ms and
reception time, ATTITUDE, RAW_IMU, and EKF_STATUS_REPORT. Onboard
VISP/VISV/XKF messages come from a DataFlash log when one is available.

The aircraft must stay disarmed. Hover is not used.
"""

from __future__ import annotations

import argparse
import csv
import json
import socket
import sys
import time
import urllib.request
from pathlib import Path


def fetch_lio(url: str) -> dict:
    try:
        with urllib.request.urlopen(url, timeout=0.3) as response:
            return json.loads(response.read().decode("utf-8"))
    except Exception:
        return {"pose": {"valid": False}}


class Relay:
    def __init__(self, host: str, port: int):
        self.sock = socket.create_connection((host, port), timeout=5)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock.settimeout(0.05)
        self.buf = b""
        hello = self.read_json(timeout=5)
        if hello.get("type") != "hello":
            raise RuntimeError("relay did not send hello")

    def close(self) -> None:
        try:
            self.sock.close()
        except OSError:
            pass

    def send(self, msg: str, fields: dict) -> None:
        self.sock.sendall((json.dumps({"type": "send", "msg": msg, "fields": fields}) + "\n").encode())

    def read_json(self, timeout: float) -> dict:
        deadline = time.time() + timeout
        while time.time() < deadline:
            if b"\n" in self.buf:
                raw, self.buf = self.buf.split(b"\n", 1)
                if raw.strip():
                    return json.loads(raw.decode("utf-8"))
                continue
            try:
                chunk = self.sock.recv(65536)
            except socket.timeout:
                continue
            if not chunk:
                raise RuntimeError("relay closed")
            self.buf += chunk
        raise TimeoutError("relay read timeout")

    def poll(self) -> list[dict]:
        out = []
        try:
            chunk = self.sock.recv(65536)
            if chunk:
                self.buf += chunk
        except socket.timeout:
            pass
        while b"\n" in self.buf:
            raw, self.buf = self.buf.split(b"\n", 1)
            if raw.strip():
                out.append(json.loads(raw.decode("utf-8")))
        return out


def ned_from_lio(pose: dict) -> dict:
    return {
        "ln": float(pose.get("x", 0.0)),
        "le": float(-pose.get("y", 0.0)),
        "ld": float(-pose.get("z", 0.0)),
        "lvn": float(pose.get("vx", 0.0)),
        "lve": float(-pose.get("vy", 0.0)),
        "lvd": float(-pose.get("vz", 0.0)),
        "dvn": float(pose.get("vx_diff", 0.0)),
        "dve": float(-pose.get("vy_diff", 0.0)),
        "dvd": float(-pose.get("vz_diff", 0.0)),
        "lroll": float(pose.get("roll", 0.0)),
        "lpitch": float(pose.get("pitch", 0.0)),
        "lyaw": float(pose.get("yaw", 0.0)),
    }


def request_interval(relay: Relay, msgid: int, hz: float) -> None:
    relay.send(
        "COMMAND_LONG",
        {
            "target_system": 1,
            "target_component": 1,
            "command": 511,
            "confirmation": 0,
            "param1": msgid,
            "param2": int(1e6 / hz),
            "param3": 0,
            "param4": 0,
            "param5": 0,
            "param6": 0,
            "param7": 0,
        },
    )


def main() -> int:
    parser = argparse.ArgumentParser(description="Record one disarmed translation or rotation test")
    parser.add_argument("--test", choices=("A", "B", "S"), required=True, help="A translation, B rotation, S stationary")
    parser.add_argument("--seconds", type=float, default=40.0)
    parser.add_argument("--relay-host", default="10.0.0.7")
    parser.add_argument("--relay-port", type=int, default=8765)
    parser.add_argument("--bridge-url", default="http://10.0.0.7:8091/api/lio")
    parser.add_argument("--out", default="")
    args = parser.parse_args()

    out = Path(args.out) if args.out else Path(f"/tmp/disarmed_test_{args.test}_{int(time.time())}.csv")
    relay = Relay(args.relay_host, args.relay_port)
    for msgid, hz in ((32, 20), (27, 20), (30, 20), (193, 10), (1, 2)):
        request_interval(relay, msgid, hz)

    armed = None
    mode = None
    local = {}
    attitude = {}
    imu = {}
    ekf = {}
    rows = []
    last_seq = None
    t_end_arm = time.time() + 3
    while time.time() < t_end_arm and armed is None:
        for msg in relay.poll():
            if msg.get("type") == "mavlink" and msg.get("msg") == "HEARTBEAT" and msg.get("fields", {}).get("type") != 6:
                armed = bool(msg["fields"].get("base_mode", 0) & 128)
                mode = msg["fields"].get("custom_mode")
        time.sleep(0.05)
    if armed:
        print("REFUSING: vehicle is armed", file=sys.stderr)
        relay.close()
        return 2
    print(f"recording test {args.test} for {args.seconds:.0f}s, disarmed, mode {mode}")
    print("Keep Hover unused. Do not arm. Propellers must stay removed.")
    if args.test == "A":
        print("Test A: pure horizontal translation, constant orientation.")
    elif args.test == "B":
        print("Test B: rotation around each axis with minimal centre translation.")
    else:
        print("Stationary check: leave the aircraft still.")

    t0 = time.time()
    while time.time() - t0 < args.seconds:
        now = time.time()
        for msg in relay.poll():
            if msg.get("type") != "mavlink":
                continue
            fields = msg.get("fields") or {}
            name = msg.get("msg")
            if name == "HEARTBEAT" and fields.get("type") != 6:
                armed = bool(fields.get("base_mode", 0) & 128)
                mode = fields.get("custom_mode")
                if armed:
                    print("ABORT: vehicle armed", file=sys.stderr)
                    relay.close()
                    return 3
            elif name == "LOCAL_POSITION_NED":
                local = {
                    "t_rx": now,
                    "t_relay": msg.get("t"),
                    "boot": fields.get("time_boot_ms"),
                    "en": fields.get("x"),
                    "ee": fields.get("y"),
                    "ed": fields.get("z"),
                    "evn": fields.get("vx"),
                    "eve": fields.get("vy"),
                    "evd": fields.get("vz"),
                }
            elif name == "ATTITUDE":
                attitude = {
                    "roll": fields.get("roll"),
                    "pitch": fields.get("pitch"),
                    "yaw": fields.get("yaw"),
                    "rollspeed": fields.get("rollspeed"),
                    "pitchspeed": fields.get("pitchspeed"),
                    "yawspeed": fields.get("yawspeed"),
                    "att_boot": fields.get("time_boot_ms"),
                }
            elif name == "RAW_IMU":
                imu = {
                    "xacc": fields.get("xacc"),
                    "yacc": fields.get("yacc"),
                    "zacc": fields.get("zacc"),
                    "xgyro": fields.get("xgyro"),
                    "ygyro": fields.get("ygyro"),
                    "zgyro": fields.get("zgyro"),
                    "imu_usec": fields.get("time_usec"),
                }
            elif name == "EKF_STATUS_REPORT":
                ekf = {
                    "ekf_flags": fields.get("flags"),
                    "ekf_vel_var": fields.get("velocity_variance"),
                    "ekf_pos_horiz_var": fields.get("pos_horiz_variance"),
                    "ekf_pos_vert_var": fields.get("pos_vert_variance"),
                    "ekf_compass_var": fields.get("compass_variance"),
                    "ekf_terrain_var": fields.get("terrain_alt_variance"),
                    "ekf_air_var": fields.get("airspeed_variance"),
                }

        payload = fetch_lio(args.bridge_url)
        pose = payload.get("pose") or {}
        seq = pose.get("seq")
        if pose.get("valid") and seq != last_seq:
            last_seq = seq
            ned = ned_from_lio(pose)
            rows.append(
                {
                    "t": now,
                    "test": args.test,
                    "stamp": pose.get("stamp"),
                    "seq": seq,
                    "vel_source": pose.get("vel_source"),
                    "diff_valid": int(bool(pose.get("diff_valid"))),
                    **ned,
                    **local,
                    **attitude,
                    **imu,
                    **ekf,
                    "armed": int(bool(armed)),
                    "mode": mode,
                }
            )
        time.sleep(0.01)

    relay.close()
    if not rows:
        print("no FAST-LIO samples recorded", file=sys.stderr)
        return 1
    fieldnames = []
    seen = set()
    for row in rows:
        for key in row:
            if key not in seen:
                seen.add(key)
                fieldnames.append(key)
    with out.open("w", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=fieldnames, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)
    print(f"wrote {len(rows)} rows to {out}")
    print("If a DataFlash log was captured, confirm VISP, VISV, XKF1, XKF3, XKF4, IMU, ATT.")
    print("VISV Ign=0 only means VisualOdom accepted the sample. Check XKF3 innovations and XKF4 velTimeout.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
