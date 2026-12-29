"""JSON <-> MAVLink helpers used by the thin drone relay.

The relay does not decide when to arm, take off, or change mode. It only
encodes messages the ground UI asked it to send, and decodes telemetry.
"""

from __future__ import annotations

import os
import time
from typing import Any

os.environ["MAVLINK20"] = "1"

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mavlink


# Messages the UI is allowed to ask the relay to emit. Anything else is dropped.
SENDABLE = {
    "HEARTBEAT",
    "COMMAND_LONG",
    "COMMAND_INT",
    "SET_MODE",
    "SET_POSITION_TARGET_LOCAL_NED",
    "SET_POSITION_TARGET_GLOBAL_INT",
    "SET_ATTITUDE_TARGET",
    "MANUAL_CONTROL",
    "MISSION_COUNT",
    "MISSION_ITEM_INT",
    "MISSION_CLEAR_ALL",
    "MISSION_REQUEST_LIST",
    "MISSION_REQUEST_INT",
    "MISSION_SET_CURRENT",
    "MISSION_ACK",
    "PARAM_REQUEST_LIST",
    "PARAM_REQUEST_READ",
    "PARAM_SET",
    "REQUEST_DATA_STREAM",
    "SET_GPS_GLOBAL_ORIGIN",
    "VISION_POSITION_ESTIMATE",
    "ODOMETRY",
    "STATUSTEXT",
    "LOG_REQUEST_LIST",
    "LOG_REQUEST_DATA",
    "LOG_REQUEST_END",
    "REMOTE_LOG_BLOCK_STATUS",
}


def json_safe(value: Any) -> Any:
    if isinstance(value, bytearray):
        value = bytes(value)
    if isinstance(value, bytes):
        return value.split(b"\x00", 1)[0].decode("utf-8", "replace")
    if isinstance(value, str):
        return value.split("\x00", 1)[0]
    if isinstance(value, (list, tuple)):
        return [json_safe(v) for v in value]
    return value


def mav_to_json(msg) -> dict[str, Any]:
    data = {k: json_safe(v) for k, v in msg.to_dict().items() if k != "mavpackettype"}
    return {
        "type": "mavlink",
        "msg": msg.get_type(),
        "sysid": msg.get_srcSystem(),
        "compid": msg.get_srcComponent(),
        "fields": data,
        "t": time.time(),
    }


def encode_field(cls, field: str, value: Any) -> Any:
    index = cls.fieldnames.index(field)
    length = cls.array_lengths[index] if index < len(cls.array_lengths) else 0
    if field == "param_id":
        length = length or 16
    if not length:
        return value
    if isinstance(value, str):
        value = value.encode("ascii", "replace")
    if isinstance(value, (bytes, bytearray)):
        return bytes(value.split(b"\x00", 1)[0][:length])
    if isinstance(value, list):
        return value[:length]
    return value


def send_mavlink(master: mavutil.mavfile, msg_name: str, fields: dict[str, Any]) -> None:
    name = msg_name.upper()
    if name not in SENDABLE:
        raise ValueError(f"message {name} is not allowed")

    send = getattr(master.mav, name.lower() + "_send")
    cls = getattr(mavlink, f"MAVLink_{name.lower()}_message")
    ordered = []
    for field in cls.fieldnames:
        if field not in fields:
            raise ValueError(f"{name} missing field {field}")
        ordered.append(encode_field(cls, field, fields[field]))
    send(*ordered)
