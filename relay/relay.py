#!/usr/bin/env python3
"""Thin companion-computer relay.

Runs on the drone CPU (or locally during simulation). It:
  * keeps a MAVLink link to ArduPilot
  * accepts JSON lines from the ground UI
  * forwards UI messages to ArduPilot and ArduPilot messages back to the UI

It does not arm, take off, plan, or apply flight logic.
"""

from __future__ import annotations

import argparse
import json
import os
import socket
import sys
import threading
import time
from pathlib import Path

os.environ["MAVLINK20"] = "1"

from pymavlink import mavutil

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from relay.protocol import mav_to_json, send_mavlink


class Relay:
    def __init__(self, master_url: str, baud: int):
        self.master_url = master_url
        self.baud = baud
        self.master = None
        self.clients: list[socket.socket] = []
        self.lock = threading.Lock()
        self.running = True
        self.last_heartbeat = 0.0

    def connect_vehicle(self) -> None:
        print(f"[relay] connecting to ArduPilot at {self.master_url}", flush=True)
        self.master = mavutil.mavlink_connection(
            self.master_url,
            baud=self.baud,
            source_system=255,
            source_component=190,
        )
        print("[relay] waiting for vehicle heartbeat", flush=True)
        hb = self.master.wait_heartbeat(timeout=30)
        if hb is None:
            raise SystemExit(f"no heartbeat from {self.master_url}")
        if not self.master.target_component:
            self.master.target_component = 1
        print(
            f"[relay] vehicle system {self.master.target_system} "
            f"component {self.master.target_component}",
            flush=True,
        )

    def broadcast(self, payload: dict) -> None:
        line = (json.dumps(payload, separators=(",", ":")) + "\n").encode("utf-8")
        dead = []
        with self.lock:
            clients = list(self.clients)
        for client in clients:
            try:
                client.sendall(line)
            except OSError:
                dead.append(client)
        if dead:
            with self.lock:
                for client in dead:
                    if client in self.clients:
                        self.clients.remove(client)
                    try:
                        client.close()
                    except OSError:
                        pass

    def vehicle_loop(self) -> None:
        while self.running:
            try:
                msg = self.master.recv_match(blocking=True, timeout=0.5)
            except Exception as exc:  # noqa: BLE001
                print(f"[relay] MAVLink read error: {exc}", flush=True)
                time.sleep(0.2)
                continue
            if msg is None:
                age = time.time() - self.last_heartbeat if self.last_heartbeat else None
                self.broadcast({"type": "link", "ok": False, "heartbeat_age": age})
                continue
            if msg.get_type() == "HEARTBEAT" and msg.get_srcSystem() == self.master.target_system:
                self.last_heartbeat = time.time()
            if msg.get_type() == "BAD_DATA":
                continue
            self.broadcast(mav_to_json(msg))

    def handle_client(self, client: socket.socket, addr) -> None:
        print(f"[relay] UI connected from {addr}", flush=True)
        client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        buf = b""
        try:
            hello = {
                "type": "hello",
                "role": "drone-relay",
                "master": self.master_url,
                "target_system": self.master.target_system,
                "target_component": self.master.target_component,
            }
            client.sendall((json.dumps(hello) + "\n").encode("utf-8"))
            while self.running:
                chunk = client.recv(4096)
                if not chunk:
                    break
                buf += chunk
                while b"\n" in buf:
                    raw, buf = buf.split(b"\n", 1)
                    if not raw.strip():
                        continue
                    if raw.lstrip().startswith(b"{"):
                        self.on_ui_line(raw)
        except OSError:
            pass
        finally:
            with self.lock:
                if client in self.clients:
                    self.clients.remove(client)
            try:
                client.close()
            except OSError:
                pass
            print(f"[relay] UI disconnected {addr}", flush=True)

    def on_ui_line(self, raw: bytes) -> None:
        try:
            payload = json.loads(raw.decode("utf-8"))
        except json.JSONDecodeError as exc:
            self.broadcast({"type": "relay_error", "error": f"bad json: {exc}"})
            return
        if payload.get("type") != "send":
            self.broadcast({"type": "relay_error", "error": "expected type=send"})
            return
        try:
            send_mavlink(self.master, payload["msg"], payload.get("fields") or {})
        except Exception as exc:  # noqa: BLE001
            self.broadcast(
                {
                    "type": "relay_error",
                    "error": str(exc),
                    "msg": payload.get("msg"),
                }
            )

    def serve(self, host: str, port: int) -> None:
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind((host, port))
        server.listen(8)
        server.settimeout(0.5)
        print(f"[relay] listening for UI on {host}:{port}", flush=True)
        try:
            while self.running:
                try:
                    client, addr = server.accept()
                except socket.timeout:
                    continue
                with self.lock:
                    self.clients.append(client)
                threading.Thread(target=self.handle_client, args=(client, addr), daemon=True).start()
        finally:
            server.close()


def main() -> None:
    parser = argparse.ArgumentParser(description="Thin ArduPilot JSON/MAVLink relay")
    parser.add_argument("--master", default="tcp:127.0.0.1:5760", help="MAVLink URL to ArduPilot")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()

    relay = Relay(args.master, args.baud)
    relay.connect_vehicle()
    threading.Thread(target=relay.vehicle_loop, daemon=True).start()
    try:
        relay.serve(args.host, args.port)
    except KeyboardInterrupt:
        relay.running = False


if __name__ == "__main__":
    main()
