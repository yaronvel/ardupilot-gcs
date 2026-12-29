"""Host-side Livox Mid-360S UDP client for the Raspberry Pi."""

from __future__ import annotations

import socket
import struct
import threading
import time
from collections import deque

import numpy as np

from livox.protocol import (
    CMD_DISCOVERY,
    CMD_PARAM_CONFIG,
    DATA_TYPE_CART32,
    HOST_CMD_PORT,
    HOST_IMU_PORT,
    HOST_POINT_PORT,
    HOST_PUSH_PORT,
    KEY_IMU_EN,
    KEY_IMU_HOST,
    KEY_PCL_DATA_TYPE,
    KEY_POINT_HOST,
    KEY_STATE_HOST,
    KEY_WORK_MODE,
    LIDAR_CMD_PORT,
    LIDAR_DISCOVERY_PORT,
    LIDAR_IMU_PORT,
    LIDAR_POINT_PORT,
    LIDAR_PUSH_PORT,
    WORK_SAMPLING,
    ip_to_bytes,
    pack_command,
    pack_key_value,
    parse_command,
    parse_data_packet,
    PointPacket,
    ImuPacket,
)


def np_scan(points: list[tuple[float, float, float]]):
    return np.asarray(points, dtype=np.float64)


class Mid360SClient:
    def __init__(self, lidar_ip: str = "127.0.0.1", host_ip: str = "127.0.0.1"):
        self.lidar_ip = lidar_ip
        self.host_ip = host_ip
        self.seq = 1
        self.running = True
        self.point_packets = 0
        self.imu_packets = 0
        self.point_count = 0
        self.last_points: deque[tuple[float, float, float, int]] = deque(maxlen=4000)
        self.last_imu: ImuPacket | None = None
        self.imu_queue: deque[tuple[float, tuple[float, float, float], tuple[float, float, float]]] = deque(maxlen=2000)
        self.scan_queue: deque = deque(maxlen=8)
        self.scan_frame: int | None = None
        self.scan_started: float | None = None
        self.scan_points: list[tuple[float, float, float]] = []
        self.lock = threading.Lock()

        self.cmd_sock = self._bind(HOST_CMD_PORT)
        self.point_sock = self._bind(HOST_POINT_PORT)
        self.imu_sock = self._bind(HOST_IMU_PORT)
        self.push_sock = self._bind(HOST_PUSH_PORT)
        self.discovery_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.discovery_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.discovery_sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self.discovery_sock.bind(("0.0.0.0", 0))
        self.discovery_sock.settimeout(0.3)

        threading.Thread(target=self._point_loop, daemon=True).start()
        threading.Thread(target=self._imu_loop, daemon=True).start()
        threading.Thread(target=self._push_loop, daemon=True).start()

    def _bind(self, port: int) -> socket.socket:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 * 1024 * 1024)
        sock.bind(("0.0.0.0", port))
        sock.settimeout(0.2)
        return sock

    def _next_seq(self) -> int:
        seq = self.seq
        self.seq += 1
        return seq

    def discover(self, timeout: float = 2.0) -> dict | None:
        packet = pack_command(
            seq_num=self._next_seq(),
            cmd_id=CMD_DISCOVERY,
            cmd_type=0,
            sender_type=0,
        )
        self.discovery_sock.sendto(packet, (self.lidar_ip, LIDAR_DISCOVERY_PORT))
        try:
            self.discovery_sock.sendto(packet, ("255.255.255.255", LIDAR_DISCOVERY_PORT))
        except OSError:
            pass
        deadline = time.time() + timeout
        while time.time() < deadline:
            try:
                data, _addr = self.discovery_sock.recvfrom(2048)
            except socket.timeout:
                continue
            cmd = parse_command(data)
            if cmd is None or cmd["cmd_id"] != CMD_DISCOVERY or cmd["cmd_type"] != 1:
                continue
            payload = cmd["data"]
            if len(payload) < 24:
                continue
            return {
                "ret_code": payload[0],
                "dev_type": payload[1],
                "serial": payload[2:18].split(b"\x00", 1)[0].decode("ascii", "ignore"),
                "lidar_ip": ".".join(str(b) for b in payload[18:22]),
                "cmd_port": struct.unpack_from("<H", payload, 22)[0],
            }
        return None

    def _host_cfg(self, dest_port: int, src_port: int) -> bytes:
        return ip_to_bytes(self.host_ip) + struct.pack("<HH", dest_port, src_port)

    def configure(self) -> None:
        items = [
            pack_key_value(KEY_PCL_DATA_TYPE, bytes([DATA_TYPE_CART32])),
            pack_key_value(KEY_POINT_HOST, self._host_cfg(HOST_POINT_PORT, LIDAR_POINT_PORT)),
            pack_key_value(KEY_IMU_HOST, self._host_cfg(HOST_IMU_PORT, LIDAR_IMU_PORT)),
            pack_key_value(KEY_STATE_HOST, self._host_cfg(HOST_PUSH_PORT, LIDAR_PUSH_PORT)),
            pack_key_value(KEY_IMU_EN, bytes([1])),
            pack_key_value(KEY_WORK_MODE, bytes([WORK_SAMPLING])),
        ]
        data = struct.pack("<HH", len(items), 0) + b"".join(items)
        packet = pack_command(
            seq_num=self._next_seq(),
            cmd_id=CMD_PARAM_CONFIG,
            cmd_type=0,
            sender_type=0,
            data=data,
        )
        self.cmd_sock.sendto(packet, (self.lidar_ip, LIDAR_CMD_PORT))
        deadline = time.time() + 1.0
        while time.time() < deadline:
            try:
                data, _addr = self.cmd_sock.recvfrom(2048)
            except socket.timeout:
                continue
            cmd = parse_command(data)
            if cmd and cmd["cmd_id"] == CMD_PARAM_CONFIG and cmd["cmd_type"] == 1:
                return

    def _point_loop(self) -> None:
        while self.running:
            try:
                data, _addr = self.point_sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break
            parsed = parse_data_packet(data)
            if not isinstance(parsed, PointPacket):
                continue
            with self.lock:
                self.point_packets += 1
                self.point_count += len(parsed.points)
                now = time.time()
                if self.scan_started is None:
                    self.scan_started = now
                    self.scan_frame = parsed.frame_cnt
                # Mid-360S point packets can keep frame_cnt at 0, so close a
                # scan on a frame change or after 100 ms.
                frame_done = parsed.frame_cnt != self.scan_frame
                time_done = now - self.scan_started >= 0.10
                if (frame_done or time_done) and self.scan_points:
                    self.scan_queue.append(np_scan(self.scan_points))
                    self.scan_points = []
                    self.scan_started = now
                    self.scan_frame = parsed.frame_cnt
                for x, y, z, reflectivity, _tag in parsed.points:
                    self.last_points.append((x, y, z, reflectivity))
                    self.scan_points.append((x, y, z))

    def _imu_loop(self) -> None:
        while self.running:
            try:
                data, _addr = self.imu_sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break
            parsed = parse_data_packet(data)
            if isinstance(parsed, ImuPacket):
                with self.lock:
                    self.imu_packets += 1
                    self.last_imu = parsed
                    self.imu_queue.append((parsed.timestamp_ns * 1e-9, parsed.gyro, parsed.accel_g))

    def _push_loop(self) -> None:
        while self.running:
            try:
                self.push_sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break

    def drain_lio_inputs(self):
        with self.lock:
            imu_batch = list(self.imu_queue)
            self.imu_queue.clear()
            scans = list(self.scan_queue)
            self.scan_queue.clear()
        return imu_batch, scans

    def snapshot(self) -> dict:
        with self.lock:
            nearest = None
            if self.last_points:
                nearest = min((x * x + y * y + z * z) ** 0.5 for x, y, z, _r in self.last_points)
            imu = None
            if self.last_imu is not None:
                imu = {
                    "gyro": self.last_imu.gyro,
                    "accel_g": self.last_imu.accel_g,
                }
            return {
                "point_packets": self.point_packets,
                "imu_packets": self.imu_packets,
                "point_count": self.point_count,
                "buffered_points": len(self.last_points),
                "nearest_m": nearest,
                "imu": imu,
            }

    def close(self) -> None:
        self.running = False
        for sock in (
            self.cmd_sock,
            self.point_sock,
            self.imu_sock,
            self.push_sock,
            self.discovery_sock,
        ):
            try:
                sock.close()
            except OSError:
                pass
