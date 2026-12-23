"""Livox Mid-360S simulator that raycasts the office and emits UDP packets."""

from __future__ import annotations

import math
import socket
import struct
import threading
import time

import numpy as np

from livox.protocol import (
    CMD_DISCOVERY,
    CMD_INFO_PUSH,
    CMD_PARAM_CONFIG,
    CMD_PARAM_INQUIRE,
    DATA_TYPE_CART32,
    DATA_TYPE_IMU,
    DEV_TYPE_MID360S,
    HOST_IMU_PORT,
    HOST_MONITOR_PORT,
    HOST_POINT_PORT,
    HOST_PUSH_PORT,
    KEY_IMU_EN,
    KEY_IMU_HOST,
    KEY_MAC,
    KEY_PATTERN_MODE,
    KEY_PCL_DATA_TYPE,
    KEY_POINT_HOST,
    KEY_PRODUCT,
    KEY_SN,
    KEY_STATE_HOST,
    KEY_VERSION_APP,
    KEY_WORK_MODE,
    KEY_WORK_STATE,
    LIDAR_CMD_PORT,
    LIDAR_DISCOVERY_PORT,
    LIDAR_IMU_PORT,
    LIDAR_POINT_PORT,
    LIDAR_PUSH_PORT,
    POINTS_PER_PACKET,
    WORK_SAMPLING,
    bytes_to_ip,
    ip_to_bytes,
    pack_cartesian_points,
    pack_command,
    pack_imu_sample,
    pack_key_value,
    pack_point_header,
    parse_command,
    parse_key_values,
)
from office_sim.raycast import boxes_to_arrays, cast_rays
from office_sim.vehicle import Vehicle
from office_sim.world import Box

# Mid-360S: 360 deg horizontal, -7 to +52 deg vertical, 0.1-40 m, 100 m cutoff.
FOV_PITCH_MIN = math.radians(-7.0)
FOV_PITCH_MAX = math.radians(52.0)
MIN_RANGE_M = 0.1
MAX_RANGE_M = 40.0
CUTOFF_RANGE_M = 100.0
POINT_RATE_HZ = 200_000
IMU_RATE_HZ = 200
FRAME_RATE_HZ = 10


class Mid360S:
    def __init__(
        self,
        boxes: list[Box],
        lidar_ip: str = "127.0.0.1",
        host_ip: str = "127.0.0.1",
        serial: str = "MID360S-SIM01",
        point_rate: int = POINT_RATE_HZ,
    ):
        self.boxes = boxes
        self.mins, self.maxs, self.refl = boxes_to_arrays(boxes)
        self.lidar_ip = lidar_ip
        self.host_ip = host_ip
        self.serial = serial.encode("ascii")[:16].ljust(16, b"\x00")
        self.point_rate = point_rate
        self.work_mode = WORK_SAMPLING
        self.imu_enabled = True
        self.pcl_type = DATA_TYPE_CART32
        self.point_dest = (host_ip, HOST_POINT_PORT)
        self.imu_dest = (host_ip, HOST_IMU_PORT)
        self.push_dest = (host_ip, HOST_PUSH_PORT)
        self.seq = 1
        self.udp_cnt = 0
        self.frame_cnt = 0
        self.scan_phase = 0.0
        self.boot_ns = time.time_ns()
        self.frame_accum = 0.0
        self.imu_accum = 0.0
        self.running = True
        self.last_points: list[tuple[float, float, float]] = []
        self.point_count = 0
        self.imu_count = 0

        self.discovery_sock = self._bind(LIDAR_DISCOVERY_PORT, broadcast=True)
        self.cmd_sock = self._bind(LIDAR_CMD_PORT)
        self.push_sock = self._bind(LIDAR_PUSH_PORT)
        self.point_sock = self._bind(LIDAR_POINT_PORT)
        self.imu_sock = self._bind(LIDAR_IMU_PORT)

        threading.Thread(target=self._recv_loop, args=(self.discovery_sock,), daemon=True).start()
        threading.Thread(target=self._recv_loop, args=(self.cmd_sock,), daemon=True).start()
        threading.Thread(target=self._push_loop, daemon=True).start()

    def _bind(self, port: int, broadcast: bool = False) -> socket.socket:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if broadcast:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 8 * 1024 * 1024)
        sock.bind(("0.0.0.0", port))
        sock.settimeout(0.2)
        return sock

    def now_ns(self) -> int:
        return time.time_ns() - self.boot_ns

    def _recv_loop(self, sock: socket.socket) -> None:
        while self.running:
            try:
                data, addr = sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break
            cmd = parse_command(data)
            if cmd is None or cmd["cmd_type"] != 0:
                continue
            self._handle_command(sock, cmd, addr)

    def _handle_command(self, sock: socket.socket, cmd: dict, addr) -> None:
        cmd_id = cmd["cmd_id"]
        if cmd_id == CMD_DISCOVERY:
            payload = (
                bytes([0, DEV_TYPE_MID360S])
                + self.serial
                + ip_to_bytes(self.lidar_ip)
                + struct.pack("<H", LIDAR_CMD_PORT)
            )
            ack = pack_command(
                seq_num=cmd["seq_num"],
                cmd_id=cmd_id,
                cmd_type=1,
                sender_type=1,
                data=payload,
            )
            sock.sendto(ack, addr)
            try:
                sock.sendto(ack, ("255.255.255.255", addr[1]))
            except OSError:
                pass
            return
        if cmd_id == CMD_PARAM_CONFIG:
            self._apply_config(cmd["data"])
            ack = pack_command(
                seq_num=cmd["seq_num"],
                cmd_id=cmd_id,
                cmd_type=1,
                sender_type=1,
                data=bytes([0, 0, 0]),
            )
            sock.sendto(ack, addr)
            return
        if cmd_id == CMD_PARAM_INQUIRE:
            ack = pack_command(
                seq_num=cmd["seq_num"],
                cmd_id=cmd_id,
                cmd_type=1,
                sender_type=1,
                data=self._inquire(cmd["data"]),
            )
            sock.sendto(ack, addr)

    def _apply_config(self, data: bytes) -> None:
        if len(data) < 4:
            return
        for key, value in parse_key_values(data[4:]):
            if key == KEY_PCL_DATA_TYPE and value:
                self.pcl_type = value[0]
            elif key == KEY_WORK_MODE and value:
                self.work_mode = value[0]
            elif key == KEY_IMU_EN and value:
                self.imu_enabled = value[0] == 1
            elif key == KEY_POINT_HOST and len(value) >= 8:
                self.point_dest = (bytes_to_ip(value[0:4]), struct.unpack_from("<H", value, 4)[0])
            elif key == KEY_IMU_HOST and len(value) >= 8:
                self.imu_dest = (bytes_to_ip(value[0:4]), struct.unpack_from("<H", value, 4)[0])
            elif key == KEY_STATE_HOST and len(value) >= 8:
                self.push_dest = (bytes_to_ip(value[0:4]), struct.unpack_from("<H", value, 4)[0])

    def _host_cfg(self, dest: tuple[str, int], src_port: int) -> bytes:
        return ip_to_bytes(dest[0]) + struct.pack("<HH", dest[1], src_port)

    def _kv_blob(self, keys: list[int] | None = None) -> bytes:
        table = {
            KEY_PCL_DATA_TYPE: bytes([self.pcl_type]),
            KEY_PATTERN_MODE: bytes([0]),
            KEY_POINT_HOST: self._host_cfg(self.point_dest, LIDAR_POINT_PORT),
            KEY_IMU_HOST: self._host_cfg(self.imu_dest, LIDAR_IMU_PORT),
            KEY_STATE_HOST: self._host_cfg(self.push_dest, LIDAR_PUSH_PORT),
            KEY_WORK_MODE: bytes([self.work_mode]),
            KEY_IMU_EN: bytes([1 if self.imu_enabled else 0]),
            KEY_SN: self.serial,
            KEY_PRODUCT: b"Mid-360S 2026/04/15".ljust(64, b"\x00"),
            KEY_VERSION_APP: bytes([1, 4, 12, 0]),
            KEY_MAC: bytes([0x02, 0x4D, 0x53, 0x36, 0x30, 0x53]),
            KEY_WORK_STATE: bytes([self.work_mode]),
        }
        selected = keys or list(table)
        blob = b""
        count = 0
        for key in selected:
            if key in table:
                blob += pack_key_value(key, table[key])
                count += 1
        return struct.pack("<HH", count, 0) + blob

    def _inquire(self, data: bytes) -> bytes:
        keys = []
        if len(data) >= 4:
            key_num = struct.unpack_from("<H", data, 0)[0]
            offset = 4
            for _ in range(key_num):
                if offset + 2 > len(data):
                    break
                keys.append(struct.unpack_from("<H", data, offset)[0])
                offset += 2
        packed = self._kv_blob(keys or None)
        # Inquire ACK is ret_code + key_num + key_value_list, with no reserved field.
        return bytes([0]) + packed[:2] + packed[4:]

    def _push_loop(self) -> None:
        while self.running:
            payload = self._kv_blob(
                [KEY_WORK_STATE, KEY_SN, KEY_PRODUCT, KEY_PCL_DATA_TYPE, KEY_IMU_EN]
            )
            packet = pack_command(
                seq_num=self.seq,
                cmd_id=CMD_INFO_PUSH,
                cmd_type=0,
                sender_type=1,
                data=payload,
            )
            self.seq += 1
            try:
                self.push_sock.sendto(packet, self.push_dest)
            except OSError:
                pass
            time.sleep(1.0)

    def _scan_directions(self, count: int) -> np.ndarray:
        idx = np.arange(count, dtype=np.float64)
        golden = math.pi * (3.0 - math.sqrt(5.0))
        azimuth = np.mod(self.scan_phase + idx * golden, 2.0 * math.pi)
        elev_u = 0.5 + 0.5 * np.sin(self.scan_phase * 1.37 + idx * 0.017)
        pitch = FOV_PITCH_MIN + (FOV_PITCH_MAX - FOV_PITCH_MIN) * elev_u
        self.scan_phase = float(np.mod(self.scan_phase + count * golden, 2.0 * math.pi))
        cp = np.cos(pitch)
        # Livox frame: x forward, y left, z up.
        dirs = np.stack((cp * np.cos(azimuth), cp * np.sin(azimuth), np.sin(pitch)), axis=1)
        return dirs

    def sample(self, vehicle: Vehicle, dt: float) -> None:
        if self.work_mode != WORK_SAMPLING:
            return
        self.imu_accum += dt
        self.frame_accum += dt
        if self.imu_accum >= 1.0 / IMU_RATE_HZ:
            imu_dt = self.imu_accum
            self.imu_accum = 0.0
            self._emit_imu(vehicle, imu_dt)
        if self.frame_accum < 1.0 / FRAME_RATE_HZ:
            return
        frame_dt = self.frame_accum
        self.frame_accum = 0.0
        count = max(POINTS_PER_PACKET, int(self.point_rate * frame_dt))
        dirs_lidar = self._scan_directions(count)
        rot = np.array(vehicle.body_to_world_rotation(), dtype=np.float64)
        dirs_world = dirs_lidar @ rot
        origin = np.array(vehicle.lidar_origin(), dtype=np.float64)
        ranges, hits = cast_rays(origin, dirs_world, self.mins, self.maxs, CUTOFF_RANGE_M)

        points_lidar = []
        vis = []
        for i in range(count):
            rng = float(ranges[i])
            if not math.isfinite(rng) or rng < MIN_RANGE_M or rng > MAX_RANGE_M:
                continue
            xyz = dirs_lidar[i] * rng
            reflectivity = int(self.refl[hits[i]]) if hits[i] >= 0 else 60
            points_lidar.append(
                (
                    int(round(xyz[0] * 1000.0)),
                    int(round(xyz[1] * 1000.0)),
                    int(round(xyz[2] * 1000.0)),
                    reflectivity,
                    0,
                )
            )
            world = origin + dirs_world[i] * rng
            vis.append((float(world[0]), float(world[1]), float(world[2])))

        self.last_points = vis[:: max(1, len(vis) // 800)]
        self.point_count += len(points_lidar)
        self._emit_points(points_lidar)

    def _emit_points(self, points: list[tuple[int, int, int, int, int]]) -> None:
        timestamp = self.now_ns()
        self.udp_cnt = 0
        for start in range(0, len(points), POINTS_PER_PACKET):
            chunk = points[start : start + POINTS_PER_PACKET]
            if len(chunk) < POINTS_PER_PACKET:
                chunk = chunk + [(0, 0, 0, 0, 0)] * (POINTS_PER_PACKET - len(chunk))
            payload = pack_cartesian_points(chunk)
            packet = pack_point_header(
                time_interval=1000,
                dot_num=POINTS_PER_PACKET,
                udp_cnt=self.udp_cnt,
                frame_cnt=self.frame_cnt,
                data_type=DATA_TYPE_CART32,
                timestamp_ns=timestamp,
                payload=payload,
            )
            self.udp_cnt = (self.udp_cnt + 1) & 0xFFFF
            try:
                self.point_sock.sendto(packet, self.point_dest)
            except OSError:
                pass
            try:
                self.point_sock.sendto(packet, ("127.0.0.1", HOST_MONITOR_PORT))
            except OSError:
                pass
        self.frame_cnt = (self.frame_cnt + 1) & 0xFF

    def _emit_imu(self, vehicle: Vehicle, dt: float) -> None:
        if not self.imu_enabled:
            return
        samples = max(1, int(IMU_RATE_HZ * dt))
        ax, ay, az, gx, gy, gz = vehicle.imu_measurement()
        step_ns = int(1e9 / IMU_RATE_HZ)
        stamp = self.now_ns() - (samples - 1) * step_ns
        for i in range(samples):
            payload = pack_imu_sample(gx, gy, gz, ax, ay, az)
            packet = pack_point_header(
                time_interval=0,
                dot_num=1,
                udp_cnt=0,
                frame_cnt=0,
                data_type=DATA_TYPE_IMU,
                timestamp_ns=stamp + i * step_ns,
                payload=payload,
            )
            try:
                self.imu_sock.sendto(packet, self.imu_dest)
            except OSError:
                pass
            self.imu_count += 1

    def close(self) -> None:
        self.running = False
        for sock in (
            self.discovery_sock,
            self.cmd_sock,
            self.push_sock,
            self.point_sock,
            self.imu_sock,
        ):
            try:
                sock.close()
            except OSError:
                pass
