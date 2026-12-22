#!/usr/bin/env python3
"""Read and write ArduPilot parameters from the command line.

Uses the running GCS relay when it is available, so the web UI can stay
connected. If the relay is down, talks MAVLink directly to SITL or the vehicle.
"""

from __future__ import annotations

import argparse
import json
import os
import socket
import sys
import time
from pathlib import Path

os.environ["MAVLINK20"] = "1"

ROOT = Path(__file__).resolve().parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

PARAM_REAL32 = 9
DEFAULT_TIMEOUT = 5.0


def normalize_name(name: str) -> str:
    name = name.strip().upper()
    if not name:
        raise SystemExit("parameter name is empty")
    if len(name) > 16:
        raise SystemExit(f"parameter name longer than 16 characters: {name}")
    return name


def parse_value(raw: str) -> float:
    try:
        return float(raw)
    except ValueError as exc:
        raise SystemExit(f"parameter value must be numeric: {raw}") from exc


def parse_pairs(tokens: list[str]) -> list[tuple[str, float]]:
    pairs: list[tuple[str, float]] = []
    i = 0
    while i < len(tokens):
        token = tokens[i]
        if "=" in token:
            name, value = token.split("=", 1)
            pairs.append((normalize_name(name), parse_value(value)))
            i += 1
            continue
        if i + 1 >= len(tokens):
            raise SystemExit(f"missing value for {token}")
        pairs.append((normalize_name(token), parse_value(tokens[i + 1])))
        i += 2
    if not pairs:
        raise SystemExit("no parameters given")
    return pairs


def parse_parm_file(path: Path) -> list[tuple[str, float]]:
    pairs: list[tuple[str, float]] = []
    for lineno, raw in enumerate(path.read_text(encoding="utf-8").splitlines(), start=1):
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        if "," in line:
            name, value = line.split(",", 1)
        elif "=" in line:
            name, value = line.split("=", 1)
        else:
            parts = line.split()
            if len(parts) != 2:
                raise SystemExit(f"{path}:{lineno}: expected NAME VALUE")
            name, value = parts
        pairs.append((normalize_name(name), parse_value(value.strip())))
    if not pairs:
        raise SystemExit(f"{path}: no parameters found")
    return pairs


def values_match(actual: float, expected: float) -> bool:
    return abs(actual - expected) <= max(1e-4, abs(expected) * 1e-5)


def format_value(value: float) -> str:
    text = f"{value:.6f}".rstrip("0").rstrip(".")
    return text if text else "0"


class RelayLink:
    def __init__(self, host: str, port: int, timeout: float):
        self.timeout = timeout
        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock.settimeout(timeout)
        self.buf = b""
        hello = self._read_json(timeout)
        if hello.get("type") != "hello":
            raise RuntimeError("relay did not send hello")
        self.target_system = int(hello.get("target_system") or 1)
        self.target_component = int(hello.get("target_component") or 1)

    def close(self) -> None:
        try:
            self.sock.close()
        except OSError:
            pass

    def _read_json(self, timeout: float) -> dict:
        deadline = time.time() + timeout
        while True:
            if b"\n" in self.buf:
                raw, self.buf = self.buf.split(b"\n", 1)
                if not raw.strip():
                    continue
                return json.loads(raw.decode("utf-8"))
            remaining = deadline - time.time()
            if remaining <= 0:
                raise TimeoutError("timed out waiting for relay")
            self.sock.settimeout(remaining)
            chunk = self.sock.recv(4096)
            if not chunk:
                raise RuntimeError("relay closed the connection")
            self.buf += chunk

    def send(self, msg: str, fields: dict) -> None:
        payload = {"type": "send", "msg": msg, "fields": fields}
        self.sock.sendall((json.dumps(payload) + "\n").encode("utf-8"))

    def wait_param(self, name: str, timeout: float) -> float:
        deadline = time.time() + timeout
        while True:
            remaining = deadline - time.time()
            if remaining <= 0:
                raise TimeoutError(f"no PARAM_VALUE for {name}")
            payload = self._read_json(remaining)
            if payload.get("type") == "relay_error":
                raise RuntimeError(payload.get("error") or "relay error")
            if payload.get("type") != "mavlink" or payload.get("msg") != "PARAM_VALUE":
                continue
            fields = payload.get("fields") or {}
            got = str(fields.get("param_id") or "").split("\x00", 1)[0]
            if got == name:
                return float(fields["param_value"])

    def get(self, name: str) -> float:
        self.send(
            "PARAM_REQUEST_READ",
            {
                "target_system": self.target_system,
                "target_component": self.target_component,
                "param_id": name,
                "param_index": -1,
            },
        )
        return self.wait_param(name, self.timeout)

    def set(self, name: str, value: float) -> float:
        self.send(
            "PARAM_SET",
            {
                "target_system": self.target_system,
                "target_component": self.target_component,
                "param_id": name,
                "param_value": value,
                "param_type": PARAM_REAL32,
            },
        )
        return self.wait_param(name, self.timeout)


class MavlinkLink:
    def __init__(self, master_url: str, timeout: float):
        from pymavlink import mavutil

        self.timeout = timeout
        self.master = mavutil.mavlink_connection(
            master_url,
            source_system=255,
            source_component=190,
        )
        hb = self.master.wait_heartbeat(timeout=timeout)
        if hb is None:
            raise TimeoutError(f"no heartbeat from {master_url}")
        if not self.master.target_component:
            self.master.target_component = 1

    def close(self) -> None:
        try:
            self.master.close()
        except Exception:
            pass

    def wait_param(self, name: str, timeout: float) -> float:
        deadline = time.time() + timeout
        while True:
            remaining = deadline - time.time()
            if remaining <= 0:
                raise TimeoutError(f"no PARAM_VALUE for {name}")
            msg = self.master.recv_match(type="PARAM_VALUE", blocking=True, timeout=remaining)
            if msg is None:
                continue
            got = str(msg.param_id).split("\x00", 1)[0]
            if got == name:
                return float(msg.param_value)

    def get(self, name: str) -> float:
        self.master.mav.param_request_read_send(
            self.master.target_system,
            self.master.target_component,
            name.encode("ascii"),
            -1,
        )
        return self.wait_param(name, self.timeout)

    def set(self, name: str, value: float) -> float:
        self.master.mav.param_set_send(
            self.master.target_system,
            self.master.target_component,
            name.encode("ascii"),
            float(value),
            PARAM_REAL32,
        )
        return self.wait_param(name, self.timeout)


def connect(args: argparse.Namespace):
    errors: list[str] = []
    if not args.direct:
        try:
            link = RelayLink(args.relay_host, args.relay_port, args.timeout)
            print(f"using relay {args.relay_host}:{args.relay_port}", flush=True)
            return link
        except OSError as exc:
            errors.append(f"relay {args.relay_host}:{args.relay_port}: {exc}")
        except Exception as exc:  # noqa: BLE001
            errors.append(f"relay {args.relay_host}:{args.relay_port}: {exc}")
    try:
        link = MavlinkLink(args.master, args.timeout)
        print(f"using MAVLink {args.master}", flush=True)
        return link
    except Exception as exc:  # noqa: BLE001
        errors.append(f"MAVLink {args.master}: {exc}")
    raise SystemExit("could not connect:\n  " + "\n  ".join(errors))


def apply_sets(link, pairs: list[tuple[str, float]]) -> int:
    failed = 0
    for name, value in pairs:
        try:
            actual = link.set(name, value)
        except Exception as exc:  # noqa: BLE001
            print(f"{name}: set failed: {exc}", file=sys.stderr)
            failed += 1
            continue
        if values_match(actual, value):
            print(f"{name} = {format_value(actual)}")
        else:
            print(
                f"{name}: requested {format_value(value)}, vehicle reported {format_value(actual)}",
                file=sys.stderr,
            )
            failed += 1
    return failed


def main() -> None:
    parser = argparse.ArgumentParser(description="Get or set ArduPilot parameters")
    parser.add_argument("--relay-host", default="127.0.0.1")
    parser.add_argument("--relay-port", type=int, default=8765)
    parser.add_argument("--master", default="tcp:127.0.0.1:5760", help="MAVLink URL if the relay is down")
    parser.add_argument("--direct", action="store_true", help="Skip the relay and use --master")
    parser.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT)
    sub = parser.add_subparsers(dest="cmd", required=True)

    get_p = sub.add_parser("get", help="Read one or more parameters")
    get_p.add_argument("names", nargs="+")

    set_p = sub.add_parser("set", help="Set one or more parameters")
    set_p.add_argument("pairs", nargs="+", help="NAME VALUE or NAME=VALUE")

    load_p = sub.add_parser("load", help="Set parameters from a parm file")
    load_p.add_argument("path")

    args = parser.parse_args()
    link = connect(args)
    failed = 0
    try:
        if args.cmd == "get":
            for raw in args.names:
                name = normalize_name(raw)
                try:
                    print(f"{name} = {format_value(link.get(name))}")
                except Exception as exc:  # noqa: BLE001
                    print(f"{name}: get failed: {exc}", file=sys.stderr)
                    failed += 1
        elif args.cmd == "set":
            failed = apply_sets(link, parse_pairs(args.pairs))
        else:
            failed = apply_sets(link, parse_parm_file(Path(args.path)))
    finally:
        link.close()
    raise SystemExit(1 if failed else 0)


if __name__ == "__main__":
    main()
