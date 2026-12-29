#!/usr/bin/env python3
"""Capture ArduPilot DataFlash logs streamed over MAVLink.

This is the pymavlink equivalent of MAVProxy's dataflash_logger. It talks
to the drone relay, starts the MAVLink logging backend, ACKs each 200-byte
block, and writes a .BIN file.

The aircraft must stay disarmed.
"""

from __future__ import annotations

import argparse
import json
import socket
import sys
import time
from pathlib import Path

START = 2147483646
STOP = 2147483645
ACK = 1
NACK = 0
BLOCK_LEN = 200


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


def block_status(relay: Relay, seqno: int, status: int) -> None:
    relay.send(
        "REMOTE_LOG_BLOCK_STATUS",
        {
            "target_system": 1,
            "target_component": 1,
            "seqno": seqno,
            "status": status,
        },
    )


def decode_block(data) -> bytes:
    if isinstance(data, list):
        return bytes(int(v) & 0xFF for v in data[:BLOCK_LEN]).ljust(BLOCK_LEN, b"\x00")
    if isinstance(data, (bytes, bytearray)):
        return bytes(data[:BLOCK_LEN]).ljust(BLOCK_LEN, b"\x00")
    if isinstance(data, str):
        raw = data.encode("latin1", "replace")
        return raw[:BLOCK_LEN].ljust(BLOCK_LEN, b"\x00")
    raise TypeError(f"unsupported log block payload {type(data)}")


def main() -> int:
    parser = argparse.ArgumentParser(description="Stream a DataFlash log over MAVLink")
    parser.add_argument("--seconds", type=float, default=20.0)
    parser.add_argument("--relay-host", default="127.0.0.1")
    parser.add_argument("--relay-port", type=int, default=8765)
    parser.add_argument("--out", default="")
    args = parser.parse_args()

    out = Path(args.out) if args.out else Path(f"/tmp/mavlink_df_{int(time.time())}.BIN")
    relay = Relay(args.relay_host, args.relay_port)

    armed = None
    t_end = time.time() + 3
    while time.time() < t_end and armed is None:
        for msg in relay.poll():
            if msg.get("type") == "mavlink" and msg.get("msg") == "HEARTBEAT" and msg.get("fields", {}).get("type") != 6:
                armed = bool(msg["fields"].get("base_mode", 0) & 128)
        time.sleep(0.05)
    if armed:
        print("REFUSING: vehicle is armed", file=sys.stderr)
        relay.close()
        return 2

    print(f"starting MAVLink DataFlash stream for {args.seconds:.0f}s -> {out}")
    block_status(relay, START, ACK)

    expected = 0
    received = 0
    drops = 0
    last_block = time.time()
    t0 = time.time()
    with out.open("wb") as fh:
        while time.time() - t0 < args.seconds:
            for msg in relay.poll():
                if msg.get("type") == "relay_error":
                    print("relay_error", msg, file=sys.stderr)
                    continue
                if msg.get("type") != "mavlink":
                    continue
                fields = msg.get("fields") or {}
                name = msg.get("msg")
                if name == "HEARTBEAT" and fields.get("type") != 6:
                    if fields.get("base_mode", 0) & 128:
                        print("ABORT: vehicle armed", file=sys.stderr)
                        block_status(relay, STOP, ACK)
                        relay.close()
                        return 3
                elif name == "REMOTE_LOG_DATA_BLOCK":
                    seq = int(fields.get("seqno", -1))
                    payload = decode_block(fields.get("data"))
                    if seq != expected:
                        drops += 1
                        block_status(relay, expected, NACK)
                    fh.write(payload)
                    block_status(relay, seq, ACK)
                    expected = seq + 1
                    received += 1
                    last_block = time.time()
            if received == 0 and time.time() - t0 > 3:
                block_status(relay, START, ACK)
            if received and time.time() - last_block > 2:
                block_status(relay, expected, NACK)
                last_block = time.time()
            time.sleep(0.005)

    block_status(relay, STOP, ACK)
    relay.close()
    size = out.stat().st_size
    print(f"wrote {received} blocks, {size} bytes, seq gaps {drops} to {out}")
    if received == 0:
        print("no REMOTE_LOG_DATA_BLOCK packets arrived", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
