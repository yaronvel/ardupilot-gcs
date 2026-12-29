#!/usr/bin/env python3
"""Local ground-station web server.

Serves the operator UI and bridges its WebSocket to the drone relay.
Flight decisions stay in the browser. This process only transports JSON.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import urllib.error
import urllib.request
from pathlib import Path

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles

STATIC = Path(__file__).resolve().parent / "static"

app = FastAPI(title="ArduPilot GCS")
app.mount("/static", StaticFiles(directory=STATIC), name="static")

RELAY_HOST = "127.0.0.1"
RELAY_PORT = 8765
LIO_URL = "http://127.0.0.1:8091/api/lio"
LIO_RESTART_URL = "http://127.0.0.1:8092/api/lio/restart"
FLIGHT_MOUNT = {"roll": 0.0, "pitch": -20.0, "yaw": 180.0}


@app.get("/")
async def index() -> FileResponse:
    return FileResponse(
        STATIC / "index.html",
        headers={"Cache-Control": "no-store"},
    )


def _fetch_lio() -> dict:
    try:
        with urllib.request.urlopen(LIO_URL, timeout=1.0) as response:
            payload = json.loads(response.read().decode("utf-8"))
    except Exception as exc:
        return {
            "valid": False,
            "source": "official FAST-LIO",
            "error": str(exc),
            "pose": {"valid": False, "x": 0.0, "y": 0.0, "z": 0.0},
            "mount": dict(FLIGHT_MOUNT),
        }
    pose = payload.get("pose") or {}
    return {
        "valid": bool(pose.get("valid")),
        "source": "official FAST-LIO",
        "pose": {
            "valid": bool(pose.get("valid")),
            "x": float(pose.get("x", 0.0)),
            "y": float(pose.get("y", 0.0)),
            "z": float(pose.get("z", 0.0)),
            "vx": float(pose.get("vx", 0.0)),
            "vy": float(pose.get("vy", 0.0)),
            "vz": float(pose.get("vz", 0.0)),
            "vx_diff": float(pose.get("vx_diff", 0.0)),
            "vy_diff": float(pose.get("vy_diff", 0.0)),
            "vz_diff": float(pose.get("vz_diff", 0.0)),
            "diff_valid": bool(pose.get("diff_valid")),
            "vel_source": str(pose.get("vel_source") or ""),
            "stamp": float(pose.get("stamp", 0.0)),
            "seq": int(pose.get("seq", 0)),
            "roll": float(pose.get("roll", 0.0)),
            "pitch": float(pose.get("pitch", 0.0)),
            "yaw": float(pose.get("yaw", 0.0)),
        },
        "mount": dict(FLIGHT_MOUNT),
    }


@app.get("/api/lio")
async def lio() -> JSONResponse:
    payload = await asyncio.to_thread(_fetch_lio)
    return JSONResponse(payload, headers={"Cache-Control": "no-store"})


def _lio_restart_request(method: str) -> dict:
    request = urllib.request.Request(LIO_RESTART_URL, method=method)
    try:
        with urllib.request.urlopen(request, timeout=5) as response:
            return json.loads(response.read().decode("utf-8"))
    except urllib.error.HTTPError as exc:
        try:
            payload = json.loads(exc.read().decode("utf-8"))
        except Exception:
            payload = {"ok": False, "error": str(exc)}
        payload.setdefault("ok", False)
        return payload
    except Exception as exc:
        return {"ok": False, "error": f"FAST-LIO restart service unavailable: {exc}"}


@app.get("/api/lio/restart")
async def lio_restart_status() -> JSONResponse:
    payload = await asyncio.to_thread(_lio_restart_request, "GET")
    return JSONResponse(payload, headers={"Cache-Control": "no-store"})


@app.post("/api/lio/restart")
async def lio_restart() -> JSONResponse:
    payload = await asyncio.to_thread(_lio_restart_request, "POST")
    code = 200 if payload.get("ok") else 503
    return JSONResponse(payload, status_code=code, headers={"Cache-Control": "no-store"})


@app.websocket("/ws")
async def ws_bridge(ws: WebSocket) -> None:
    await ws.accept()
    try:
        reader, writer = await asyncio.open_connection(RELAY_HOST, RELAY_PORT)
    except OSError as exc:
        await ws.send_json({"type": "gcs_error", "error": f"relay unavailable: {exc}"})
        await ws.close()
        return

    async def relay_to_ui() -> None:
        while True:
            line = await reader.readline()
            if not line:
                break
            try:
                payload = json.loads(line.decode("utf-8"))
            except json.JSONDecodeError:
                continue
            await ws.send_json(payload)

    async def ui_to_relay() -> None:
        while True:
            payload = await ws.receive_json()
            writer.write((json.dumps(payload) + "\n").encode("utf-8"))
            await writer.drain()

    tasks = [asyncio.create_task(relay_to_ui()), asyncio.create_task(ui_to_relay())]
    try:
        done, pending = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
        for task in pending:
            task.cancel()
        for task in done:
            exc = task.exception() if not task.cancelled() else None
            if exc and not isinstance(exc, WebSocketDisconnect):
                raise exc
    except WebSocketDisconnect:
        pass
    finally:
        for task in tasks:
            task.cancel()
        writer.close()
        try:
            await writer.wait_closed()
        except Exception:
            pass


def main() -> None:
    parser = argparse.ArgumentParser(description="ArduPilot GCS web server")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--relay-host", default="127.0.0.1")
    parser.add_argument("--relay-port", type=int, default=8765)
    parser.add_argument(
        "--lio-url",
        default="",
        help="Official FAST-LIO bridge URL. Defaults to http://<relay-host>:8091/api/lio",
    )
    args = parser.parse_args()

    global RELAY_HOST, RELAY_PORT, LIO_URL, LIO_RESTART_URL
    RELAY_HOST = args.relay_host
    RELAY_PORT = args.relay_port
    LIO_URL = args.lio_url or f"http://{args.relay_host}:8091/api/lio"
    LIO_RESTART_URL = f"http://{args.relay_host}:8092/api/lio/restart"

    import uvicorn

    uvicorn.run(app, host=args.host, port=args.port, log_level="info")


if __name__ == "__main__":
    main()
