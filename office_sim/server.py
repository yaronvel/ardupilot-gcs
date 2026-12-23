#!/usr/bin/env python3
"""Office simulator: MAVLink flight, Mid-360S UDP lidar, and viewer telemetry."""

from __future__ import annotations

import argparse
import json
import os
import select
import socket
import sys
import threading
import time
from pathlib import Path

os.environ["MAVLINK20"] = "1"
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from office_sim.lidar import Mid360S
from office_sim.mavlink_fc import OfficeFlightController
from office_sim.vehicle import FLOW_NOISE_MPS, GPS_ENABLE, MODE_NAMES, Vehicle
from office_sim.world import office_boxes


class OfficeSim:
    def __init__(
        self,
        mavlink_url: str,
        viewer_port: int,
        point_rate: int,
        gps_enable: int = GPS_ENABLE,
        flow_noise: float = FLOW_NOISE_MPS,
    ):
        self.boxes = office_boxes()
        self.vehicle = Vehicle(gps_enable=gps_enable, flow_noise=flow_noise)
        self.fc = OfficeFlightController(mavlink_url, self.vehicle)
        self.lidar = Mid360S(self.boxes, point_rate=point_rate)
        self.viewer_port = viewer_port
        self.clients: list[socket.socket] = []
        self.client_bufs: dict[socket.socket, bytes] = {}
        self.lock = threading.Lock()
        self.running = True

    def snapshot(self) -> dict:
        v = self.vehicle
        nav_x, nav_y, nav_z = v.nav_pose()
        return {
            "type": "state",
            "armed": v.armed,
            "mode": MODE_NAMES.get(v.mode, str(v.mode)),
            "x": v.x,
            "y": v.y,
            "z": v.z,
            "yaw": v.yaw,
            "est_x": nav_x,
            "est_y": nav_y,
            "est_z": nav_z,
            "est_valid": True,
            "lio_enable": v.lio_enable,
            "lio_usable": v.lio_usable(),
            "pos_source": v.pos_source(),
            "lidar_points": self.lidar.last_points,
            "lidar_count": self.lidar.point_count,
            "imu_count": self.lidar.imu_count,
        }

    def world_message(self) -> dict:
        return {"type": "world", "boxes": [box.as_dict() for box in self.boxes]}

    def serve_viewer(self) -> None:
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(("127.0.0.1", self.viewer_port))
        server.listen(4)
        server.settimeout(0.5)
        print(f"[office] viewer telemetry on 127.0.0.1:{self.viewer_port}", flush=True)
        while self.running:
            try:
                client, _addr = server.accept()
            except socket.timeout:
                continue
            client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            with self.lock:
                self.clients.append(client)
                self.client_bufs[client] = b""
            client.sendall((json.dumps(self.world_message()) + "\n").encode("utf-8"))

    def broadcast(self, payload: dict) -> None:
        line = (json.dumps(payload) + "\n").encode("utf-8")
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
                    self._drop_client(client)

    def _drop_client(self, client: socket.socket) -> None:
        if client in self.clients:
            self.clients.remove(client)
        self.client_bufs.pop(client, None)
        try:
            client.close()
        except OSError:
            pass

    def poll_viewer_commands(self) -> None:
        with self.lock:
            clients = list(self.clients)
        dead = []
        if not clients:
            return
        try:
            readable, _, _ = select.select(clients, [], [], 0)
        except (OSError, ValueError):
            return
        for client in readable:
            try:
                chunk = client.recv(4096)
            except OSError:
                dead.append(client)
                continue
            if not chunk:
                dead.append(client)
                continue
            buf = self.client_bufs.get(client, b"") + chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                self._handle_viewer_command(line)
            self.client_bufs[client] = buf
        if dead:
            with self.lock:
                for client in dead:
                    self._drop_client(client)

    def _handle_viewer_command(self, line: bytes) -> None:
        try:
            msg = json.loads(line.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            return
        if msg.get("type") == "set_lio":
            enabled = bool(msg.get("enabled"))
            self.vehicle.set_lio_enable(enabled)
            source = self.vehicle.pos_source()
            print(
                f"[office] FAST-LIO2 {'enabled' if enabled else 'disabled'}  POS_SOURCE={source}",
                flush=True,
            )

    def run(self) -> None:
        threading.Thread(target=self.serve_viewer, daemon=True).start()
        print("[office] Mid-360S discovery :56000  cmd :56100  points :56300  imu :56400", flush=True)
        print(
            f"[office] GPS_ENABLE={self.vehicle.gps_enable}  FLOW_ENABLE={self.vehicle.flow_enable}  POS_SOURCE={self.vehicle.pos_source()}",
            flush=True,
        )
        last = time.time()
        last_hb = 0.0
        last_tel = 0.0
        last_view = 0.0
        while self.running:
            now = time.time()
            dt = min(0.05, now - last)
            last = now
            self.fc.poll()
            self.poll_viewer_commands()
            self.vehicle.step(dt)
            hit = self.vehicle.hit_object(self.boxes)
            if hit is not None:
                message = (
                    f"[office] CRASH: hit {hit} at "
                    f"x={self.vehicle.x:.2f} y={self.vehicle.y:.2f} z={self.vehicle.z:.2f}. "
                    "Simulation aborted."
                )
                print(message, flush=True)
                self.broadcast(
                    {
                        "type": "crash",
                        "object": hit,
                        "x": self.vehicle.x,
                        "y": self.vehicle.y,
                        "z": self.vehicle.z,
                        "message": message,
                    }
                )
                self.running = False
                raise SystemExit(1)
            self.lidar.sample(self.vehicle, dt)
            if now - last_hb >= 1.0:
                self.fc.send_heartbeat()
                last_hb = now
            if now - last_tel >= 0.1:
                self.fc.send_telemetry()
                last_tel = now
            if now - last_view >= 0.1:
                self.broadcast(self.snapshot())
                last_view = now
            time.sleep(0.005)


def main() -> None:
    parser = argparse.ArgumentParser(description="3D office simulator with Mid-360S")
    parser.add_argument("--mavlink", default="tcpin:0.0.0.0:5760")
    parser.add_argument("--viewer-port", type=int, default=8770)
    parser.add_argument("--point-rate", type=int, default=200000)
    parser.add_argument("--gps-enable", type=int, default=GPS_ENABLE, help="0 disables GPS")
    parser.add_argument("--flow-noise", type=float, default=FLOW_NOISE_MPS, help="Optical flow noise, m/s")
    args = parser.parse_args()
    OfficeSim(
        args.mavlink,
        args.viewer_port,
        args.point_rate,
        gps_enable=args.gps_enable,
        flow_noise=args.flow_noise,
    ).run()


if __name__ == "__main__":
    main()
