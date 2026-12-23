"""Livox Mid-360 / Mid-360S UDP protocol.

Packet layouts follow the official Mid-360 series Ethernet protocol, which
also covers Mid-360S. Device type 35 is Mid-360S.
"""

from __future__ import annotations

import struct
import zlib
from dataclasses import dataclass

DEV_TYPE_MID360S = 35
LIDAR_DISCOVERY_PORT = 56000
LIDAR_CMD_PORT = 56100
LIDAR_PUSH_PORT = 56200
LIDAR_POINT_PORT = 56300
LIDAR_IMU_PORT = 56400
HOST_CMD_PORT = 56101
HOST_PUSH_PORT = 56201
HOST_POINT_PORT = 56301
HOST_IMU_PORT = 56401
# Local copy of point packets for the launcher. Not a Mid-360 host port.
HOST_MONITOR_PORT = 56302

DATA_TYPE_IMU = 0
DATA_TYPE_CART32 = 1
POINTS_PER_PACKET = 96
POINT_SIZE = 14
IMU_SIZE = 24
POINT_HEADER_SIZE = 36

CMD_DISCOVERY = 0x0000
CMD_PARAM_CONFIG = 0x0100
CMD_PARAM_INQUIRE = 0x0101
CMD_INFO_PUSH = 0x0102
CMD_REBOOT = 0x0200

WORK_SAMPLING = 0x01
WORK_IDLE = 0x02

KEY_PCL_DATA_TYPE = 0x0000
KEY_PATTERN_MODE = 0x0001
KEY_LIDAR_IPCFG = 0x0004
KEY_STATE_HOST = 0x0005
KEY_POINT_HOST = 0x0006
KEY_IMU_HOST = 0x0007
KEY_WORK_MODE = 0x001A
KEY_IMU_EN = 0x001C
KEY_SN = 0x8000
KEY_PRODUCT = 0x8001
KEY_VERSION_APP = 0x8002
KEY_MAC = 0x8005
KEY_WORK_STATE = 0x8006


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def crc32_livox(data: bytes) -> int:
    return zlib.crc32(data) & 0xFFFFFFFF


def ip_to_bytes(ip: str) -> bytes:
    parts = [int(p) for p in ip.split(".")]
    if len(parts) != 4:
        raise ValueError(f"bad IPv4 address: {ip}")
    return bytes(parts)


def bytes_to_ip(raw: bytes) -> str:
    return ".".join(str(b) for b in raw[:4])


def pack_point_header(
    *,
    time_interval: int,
    dot_num: int,
    udp_cnt: int,
    frame_cnt: int,
    data_type: int,
    timestamp_ns: int,
    payload: bytes,
) -> bytes:
    length = POINT_HEADER_SIZE + len(payload)
    header = bytearray(POINT_HEADER_SIZE)
    header[0] = 0
    struct.pack_into("<H", header, 1, length)
    struct.pack_into("<H", header, 3, time_interval)
    struct.pack_into("<H", header, 5, dot_num)
    struct.pack_into("<H", header, 7, udp_cnt)
    header[9] = frame_cnt & 0xFF
    header[10] = data_type
    header[11] = 0
    crc = crc32_livox(struct.pack("<Q", timestamp_ns) + payload)
    struct.pack_into("<I", header, 24, crc)
    struct.pack_into("<Q", header, 28, timestamp_ns)
    return bytes(header) + payload


def pack_cartesian_points(points: list[tuple[int, int, int, int, int]]) -> bytes:
    payload = bytearray()
    for x_mm, y_mm, z_mm, reflectivity, tag in points:
        payload.extend(struct.pack("<iiiBB", x_mm, y_mm, z_mm, reflectivity, tag))
    return bytes(payload)


def pack_imu_sample(gx: float, gy: float, gz: float, ax: float, ay: float, az: float) -> bytes:
    return struct.pack("<ffffff", gx, gy, gz, ax, ay, az)


@dataclass
class PointPacket:
    timestamp_ns: int
    udp_cnt: int
    frame_cnt: int
    data_type: int
    points: list[tuple[float, float, float, int, int]]


@dataclass
class ImuPacket:
    timestamp_ns: int
    gyro: tuple[float, float, float]
    accel_g: tuple[float, float, float]


def parse_data_packet(packet: bytes) -> PointPacket | ImuPacket | None:
    if len(packet) < POINT_HEADER_SIZE:
        return None
    version = packet[0]
    length = struct.unpack_from("<H", packet, 1)[0]
    if version != 0 or length > len(packet):
        return None
    data_type = packet[10]
    timestamp_ns = struct.unpack_from("<Q", packet, 28)[0]
    payload = packet[POINT_HEADER_SIZE:length]
    if data_type == DATA_TYPE_IMU:
        if len(payload) < IMU_SIZE:
            return None
        gx, gy, gz, ax, ay, az = struct.unpack_from("<ffffff", payload, 0)
        return ImuPacket(timestamp_ns, (gx, gy, gz), (ax, ay, az))
    if data_type != DATA_TYPE_CART32:
        return None
    points = []
    for offset in range(0, len(payload) - POINT_SIZE + 1, POINT_SIZE):
        x_mm, y_mm, z_mm, reflectivity, tag = struct.unpack_from("<iiiBB", payload, offset)
        if x_mm == 0 and y_mm == 0 and z_mm == 0:
            continue
        points.append((x_mm / 1000.0, y_mm / 1000.0, z_mm / 1000.0, reflectivity, tag))
    return PointPacket(timestamp_ns, struct.unpack_from("<H", packet, 7)[0], packet[9], data_type, points)


def pack_command(
    *,
    seq_num: int,
    cmd_id: int,
    cmd_type: int,
    sender_type: int,
    data: bytes = b"",
) -> bytes:
    length = 24 + len(data)
    frame = bytearray(length)
    frame[0] = 0xAA
    frame[1] = 0
    struct.pack_into("<H", frame, 2, length)
    struct.pack_into("<I", frame, 4, seq_num)
    struct.pack_into("<H", frame, 8, cmd_id)
    frame[10] = cmd_type
    frame[11] = sender_type
    crc16 = crc16_ccitt_false(frame[:18])
    struct.pack_into("<H", frame, 18, crc16)
    crc32 = crc32_livox(data) if data else 0
    struct.pack_into("<I", frame, 20, crc32)
    frame[24:] = data
    return bytes(frame)


def parse_command(packet: bytes) -> dict | None:
    if len(packet) < 24 or packet[0] != 0xAA:
        return None
    length = struct.unpack_from("<H", packet, 2)[0]
    if length > len(packet) or length < 24:
        return None
    return {
        "seq_num": struct.unpack_from("<I", packet, 4)[0],
        "cmd_id": struct.unpack_from("<H", packet, 8)[0],
        "cmd_type": packet[10],
        "sender_type": packet[11],
        "data": packet[24:length],
    }


def pack_key_value(key: int, value: bytes) -> bytes:
    return struct.pack("<HH", key, len(value)) + value


def parse_key_values(blob: bytes) -> list[tuple[int, bytes]]:
    items = []
    offset = 0
    while offset + 4 <= len(blob):
        key, length = struct.unpack_from("<HH", blob, offset)
        offset += 4
        items.append((key, blob[offset : offset + length]))
        offset += length
    return items
